//! A crowd: many units on routes, kept off each other.
//!
//! A [`Crowd`] owns its units' bodies ([`Mover`]) and routes ([`Follow`]) and
//! moves them together a tick at a time, so that each steers round the others
//! ([`avoid`]) and any that still overlap are pushed apart. It
//! builds on [`Mover`], [`Follow`] and [`choose`](crate::avoid::choose), which
//! can each be used on their own; a game that has a mover of its own can take
//! those and leave the crowd.
//!
//! The sources are those of the parts: Reynolds, "Steering Behaviors for
//! Autonomous Characters", GDC 1999, for following a route and for separation
//! (units that overlap push each other apart); the sampled velocity
//! obstacles of [`avoid`] for steering round others; and
//! Mononen's Detour crowd (Recast & Detour, zlib; the method only) for what a
//! unit looks at: the nearest few neighbours and the nearest few walls, the
//! walls fetched again once the unit has moved a quarter of the reach.
//!
//! # One tick
//!
//! Every decision reads a snapshot taken at the start of the tick, so what
//! happens does not depend on the order the units are visited, and units are
//! visited in id order only because events come out that way. One thing in
//! step 1 does depend on it, and is said there.
//!
//! 1. **Snapshot.** Each unit at rest decides whether it is going home (see
//!    [Going home](#going-home)). Units that are going home and getting
//!    nowhere then swap homes with mates (see [Swapping
//!    homes](#going-home)): they are taken in ascending id order, and a unit
//!    that swapped takes no other swap that tick, so this is the one step that
//!    depends on the order of the units. Then each unit's exact position,
//!    velocity, radius and weight, and whether it is *on its way*: it has a
//!    route and the route is [`Moving`](Status::Moving), or it is going home.
//! 2. **Neighbours.** The units are put in a grid of cells as wide as the
//!    reach by counting sort. Each unit on its way looks in the nine cells
//!    round it for units within `reach` of it, sorted by distance and then id,
//!    and keeps the nearest `max_neighbours`. A unit that is not on its way
//!    looks too if one that is came within reach of it, and otherwise stands
//!    still. (A unit that waits to go home counts the ticks that no unit on
//!    its way has been near it, in the same grid.)
//! 3. **Walls.** A unit's walls are fetched again if it has moved more than a
//!    quarter of `wall_reach` since it last fetched them (a little more for
//!    some units, by id, so that units that set out together do not all
//!    fetch on one tick), every `wall_refresh`
//!    ticks (offset by its id, so that units do not all do it on the same
//!    tick), after [`obstacles_changed`](Crowd::obstacles_changed) and after
//!    [`place`](Crowd::place).
//! 4. **Choose.** A unit on a [`Moving`](Status::Moving) route asks its route
//!    what it wants and how far it has to go (a unit going home, to be
//!    stopped on its home in a straight line), and then
//!    [`choose`](crate::avoid::choose)s a velocity among its neighbours and
//!    its nearest `max_walls` walls. A unit that is not on its way, with one
//!    that is near it, wants to stand still and chooses in the same way, so
//!    it gives way to a unit that is going to run into it. It takes the same
//!    share of the avoidance as any other unit does, by weight; units that
//!    are on their way choose first, and what they chose does not depend on
//!    what the units at rest choose. A unit that has been held up for a while
//!    pays more for standing still ([`Weights::restless`](crate::Weights)), so
//!    that two units that each wait for the other do not wait for ever.
//! 5. **Step.** Each unit takes a [`Mover::step`] toward the velocity it
//!    chose.
//! 6. **Separation.** Every pair of units whose centres are now closer than
//!    their radii together are pushed apart, along the line between their
//!    centres, by `stiffness` thousandths of the overlap, shared in eighths
//!    by weight as in avoidance: the lighter unit moves more. Pushes are
//!    summed in whole micrometres and each unit is moved once, by
//!    [`Mover::push`], so the order of the pairs does not matter. Centres
//!    that coincide are pushed along x, the lower id toward -x.
//! 7. **Update.** Each unit's route looks at where it got to. Events come out
//!    in id order, and for each unit in the order things happened:
//!    [`Event::Corner`] for every corner passed (those skipped count), then
//!    the change of [`Status`], if there is one.
//! 8. **Groups.** A group whose members have all arrived says
//!    [`Event::GroupArrived`] and is dissolved, after the events of the units.
//!    Groups are taken in ascending id order, so their events are too.
//!
//! # Groups
//!
//! [`Crowd::move_group`] sends units to one place together: each follows the
//! one route, and then walks to a spot of its own near the goal. The members
//! go at the speed of the slowest of them, and they do not keep a shape on
//! the way. See [`group`](crate::group) for choosing the spots.
//!
//! A route is found on one mesh, and units of different classes walk on
//! different meshes. A group of more than one class is sent with
//! [`Crowd::move_group_by_layer`], which takes a route for each layer: it is
//! one group all the same, with one speed (the slowest member's, of whatever
//! class) and one [`Event::GroupArrived`].
//!
//! Members steer round each other as they steer round any unit. The plan for
//! this crate had them pushed apart by separation alone, and that was tried
//! first, and then again once [`Follow`] stopped asking for a new route for a
//! unit that is pushed off its leg (see
//! [`FollowSettings::lost_reach`]). With members left out of each other's
//! neighbours, 48 groups of 10 units on open ground, on 12 random maps,
//! arrive 415 of 480 against 359 with full avoidance, and eight units file
//! through a gap one unit wide by tick 100 against 149; but two members of a
//! group stayed overlapped by 559 mm of 1000 for half a second, and two units
//! of different groups by 355 mm, where steering round each other it is 0 and
//! 2 mm, and the members of two groups of six crossing head on overlapped by
//! 205 mm against 0. Sent one by one to the same spots, the same units arrive
//! 348 of 480.
//!
//! The price is that a member in place gives way, as a unit at rest does, to
//! the members that come after it. When a group arrives its members are near
//! their spots and not always on them: in the same groups of 10, 42 of the 50
//! members of the 5 groups that arrive whole were more than 100 mm off their
//! spots (against 27 of 120 with separation alone), and 2.8 m is the furthest
//! in the gap. Making members that are in place stand firm against those still
//! walking jammed the gap (seven of eight arrive), and sending a member that
//! was pushed off its spot back to it at once kept the groups from ever being
//! done: a member that went back no longer counted as arrived, and its going
//! back set the others moving. So members go back as any unit does, when it
//! is quiet, and stay arrived while they do: see [Going
//! home](#going-home).
//!
//! A member that has arrived holds its spot against a mate that has not in
//! separation: the one still walking, or going back to its spot, takes the
//! whole push, so that the members that come after do not shove those already
//! in place so far. This holds between classes: in a group of more than one
//! class (see [`Crowd::move_group_by_layer`]), an arrived member holds its
//! spot against a mate of any class, so a light member in its spot is not
//! pushed off it by a heavier mate that is still walking, where a unit of
//! another group, or of none, pushes it by weight. Once the group has
//! arrived, the units are ordinary units again, and their spots are still
//! their homes.
//!
//! # Going home
//!
//! A unit at rest gives way to the units that come its way, and stays where
//! it gave way to unless it goes back. Each unit has a *home*
//! ([`Crowd::home`]): where it was added or [`place`](Crowd::place)d, where
//! the last route that it [`Arrived`](Status::Arrived) at ended (its goal, or
//! its spot, for a member of a group), or the place that it gave up trying to
//! get back to. A unit that is given a route, is [`stop`](Crowd::stop)ped, or
//! reports [`Stalled`](Event::Stalled) or [`NeedsRoute`](Event::NeedsRoute)
//! has none, until it next comes to rest in one of those ways. The home is the
//! unit's and not its group's, so a unit goes on going back after its group
//! has arrived and gone.
//!
//! A unit at rest more than `home_reach` (300 mm) from its home waits until
//! it is quiet: no unit that is on its way, not counting those going home
//! themselves, has been within `home_quiet_reach` (4 m) of it for `home_quiet`
//! ticks (20, a second). Then, if home is in
//! [`line_of_sight`](NavMesh::line_of_sight), it goes home: it asks for the
//! velocity that is straight at home and stops on it, and
//! [`choose`](crate::avoid::choose)s as any unit does, among the others and
//! the walls. There is no route, and nothing is allocated. It stops within
//! `follow.arrive_reach` of home. If its distance has not fallen by that much
//! in `home_patience` ticks (200, ten seconds) it gives up, and takes the
//! place it is at for its home; if home goes out of sight it waits again.
//! Members of a band may swap homes before they give up: see below.
//!
//! Other units treat a unit that is going home as one that is on its way:
//! they steer round it, and units at rest give way to it. A unit going home
//! does not push the units at rest that are in their places (within
//! `home_reach` of their own homes), which it goes round, and which count as
//! standing; they gave way to the others and went back, and a unit that
//! pushed them would send each of them on its way back in turn. It does not
//! count as traffic for another unit that waits to go home, so that units
//! that are going home do not keep each other waiting.
//!
//! **Swapping homes.** A spot of a group is a hole in a formation that
//! the members that are in place can close round: a member that arrived,
//! was pushed out of its spot by those that came after it, and found it
//! walled in by them (spots are `2r + 100` mm apart, so a unit cannot pass
//! between two of them) cannot walk home, and no route or direction sampled
//! gets it in. So the hole is passed outward. Each member keeps a *band*,
//! the group it was last sent with by [`move_group`](Crowd::move_group),
//! until it is given a route, stopped, or sent with another group; it
//! outlasts the group. A unit of a band that is going home and has got no
//! nearer by `follow.arrive_reach` in `home_swap_after` ticks (20, one
//! second), and again when it would give up, asks to swap homes with a mate:
//! a unit of the same band that walks on the same layer, at rest and not going
//! home, with a home. A home is a point, and a point of one layer's ground need
//! not be ground of another layer's, where a group has more than one class of
//! unit: a unit that took the home of a mate of another layer could have no
//! sight of it over its own mesh, and would wait for ever. Of those
//! mates for which it is nearer to the mate's home than to its own, and for
//! which the two together are nearer to their homes after the swap than
//! before (the squares of the two distances sum to less), it takes the one
//! whose home is nearest to the unit, then the one nearest to it, then the
//! lowest id. The two exchange homes. The mate is now away from home, which is
//! the hole next to it, and goes there when it is quiet; the unit goes for the
//! place that the mate leaves. A swap can be asked for again by either, and so
//! the hole passes outward to the unit, one mate at a time. Each unit counts
//! its swaps since its home was set, by arriving, by
//! [`place`](Crowd::place) or by giving up, and takes part in no more than
//! `home_swaps` (8) of them, so the chain ends; a unit that cannot swap gives
//! up as before. A unit that was sent alone has no band, so a game's own goal
//! for a lone unit never moves. A swap is made between the units that are not
//! in a group, once the group has arrived: while it walks, swaps took
//! mates out of spots that others had yet to reach, and fewer units arrived
//! (433 of 480 in the groups with new routes, against 437), so a member whose
//! group has not arrived tries again later instead of giving up. Swapping
//! is the one step in a tick that depends on the order of the units: units
//! that ask are taken in ascending id order, and a unit swaps no more than
//! once a tick, so the answer is the same for the same crowd. It allocates
//! nothing.
//!
//! A unit that goes home keeps its status. One that has arrived is still
//! [`Arrived`](Status::Arrived) in its [`AgentView`], and there is no event
//! when it goes or when it is back; a group that has said
//! [`Event::GroupArrived`] has said it, and says nothing when a member goes
//! back to its spot.
//!
//! What it does, on the 12 random maps of the tests, 40 units on a 20 by 14 m
//! map: 100 ticks after the end of 600, 88 per cent of the units that arrived
//! on open ground, each to a goal of its own, are within 200 mm of their goals
//! (42 per cent without), the median 3 mm (381 mm); and 100 ticks after a
//! group of 10 arrived, 82 per cent of its members, in the groups that arrive
//! whole, are within 200 mm of their spots (18 per cent), 88 per cent within
//! 300 mm, or 300 ticks after, 96 per cent within 200 mm and none more than
//! 278 mm away. Where members are given new routes and many are still
//! walking, 56 per cent at 100 ticks and 73 per cent at 300. The number of
//! units that arrive is no lower by more than noise (360 of 480 in groups
//! against 359, 437 against 441).
//!
//! What it does not do: it is slow. A member goes only after 20 quiet
//! ticks, a swap is asked for after 20 more, and a hole that is passed out
//! through two or three mates takes about 50 ticks a mate (a second to be
//! quiet, a second to be sure, and the walk), so a hundred ticks after the
//! group arrived, 68 per cent of the members are within 200 mm of their
//! spots on the 60 random maps of a larger run (87 per cent at 300 ticks;
//! without swaps 71 and 80), and a unit waits while any unit that is on
//! its way is within 4 m of it, so in a busy place it waits a long time.
//! `home_reach` is a middle course between the two costs of a smaller one,
//! more units going back and getting in the way of each other (with 200 mm,
//! 3 groups of 48 arrive whole where 5 do, and 471 of 480 units sent one by
//! one with new routes arrive where 474 do), and a larger one, units left
//! further off. `Coord::MAX` turns going home off.
//!
//! # What stays the game's
//!
//! - **Planning.** A crowd never plans a route. On [`Event::NeedsRoute`] and
//!   [`Event::Stalled`] the game plans again, from the unit's own place
//!   ([`AgentView::at`]) with
//!   [`find_path_between`](NavMesh::find_path_between), and calls
//!   [`set_route`](Crowd::set_route); on [`Event::Arrived`] there is nothing
//!   to do. A route planned from the unit's point alone starts on the lowest
//!   polygon the point is on, which at a corner where two walls meet may not
//!   be the unit's: see [`find_path`](NavMesh::find_path).
//! - **Crushing and passing through.** Units never pass through each other
//!   here. A game where a tank crushes infantry, or friends pass through
//!   each other, moves those units itself, or leaves them out of the crowd.
//! - **Aircraft and heights.** A unit walks on one mesh, on one surface.
//! - **Holding a place.** A unit at rest gives way, as a unit that is on its
//!   way does, and goes back to its home when it is quiet (see [Going
//!   home](#going-home)). A game that wants a unit to hold its place gives it
//!   a weight a good deal more than the others (a hundred times is enough to
//!   take none of the avoidance), and one that wants it back at its place at
//!   once sends it there.
//! - **Moving a unit out of a doorway.** The crowd moves a unit at rest only
//!   to give way and by separation. Clearing a doorway is the game's choice.
//!
//! Avoidance is sampled, so units can still touch in crowds; separation
//! resolves that. Two units head on in a gap one unit wide cannot both pass,
//! and report [`Event::Stalled`].

use crate::angle::Angle;
use crate::avoid::{self, AvoidSettings, Neighbour, Wish};
use crate::follow::{self, Follow, FollowSettings, Status};
use crate::geom::{Coord, Point, dist_sq};
use crate::group::{GroupId, member_route};
use crate::mesh::{Location, NavMesh};
use crate::motion::{Kinematics, Mover, Velocity};
use crate::path::Path;

/// The furthest, in micrometres, that two units are looked at as neighbours.
const MOST_REACH: i64 = 1 << 26;

/// The id of a unit in a [`Crowd`], handed out in order and never reused.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct AgentId(u32);

impl AgentId {
    /// The number of the id: the first unit added to a crowd is 0.
    pub const fn index(self) -> u32 {
        self.0
    }
}

/// What a unit is, as the crowd needs to know.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AgentSpec {
    /// The place in the list of meshes given to [`Crowd::tick`] of the ground
    /// it walks on.
    pub layer: u16,
    /// What it can do, and how big it is.
    pub limits: Kinematics,
    /// How heavy it is. Of two units that meet, each takes a share of the
    /// avoidance in proportion to the other's weight, so a heavy unit holds
    /// its line and a light one steps aside. Equal weights share equally.
    pub weight: u16,
}

/// What a crowd looks at, and how often.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CrowdSettings {
    /// How routes are followed.
    pub follow: FollowSettings,
    /// How units choose a velocity among others.
    pub avoid: AvoidSettings,
    /// How near, in millimetres between centres, another unit must be to
    /// count as a neighbour. No more than 67 m.
    pub reach: Coord,
    /// The most neighbours a unit looks at: the nearest.
    pub max_neighbours: u8,
    /// How far, in millimetres, round a unit to fetch walls. A unit fetches
    /// them again when it has gone a quarter of this, or a little more, and
    /// avoidance looks at walls up to a quarter of the horizon's travel at
    /// top speed away, so this should be at least a half more than that: 6 m
    /// serves a unit of 5 m/s at 20 ticks a second and the default horizon.
    pub wall_reach: Coord,
    /// The most walls a unit looks at: the nearest.
    pub max_walls: u8,
    /// Ticks between fetches of a unit's walls. 0 is taken as 1.
    pub wall_refresh: u32,
    /// The part of an overlap, in thousandths, that separation removes each
    /// tick, no more than 1000.
    pub stiffness: u32,
    /// How far, in millimetres, a unit at rest may be from its home before it
    /// goes back: more than this, and it waits for it to be quiet. It goes
    /// until it is within `follow.arrive_reach`. See [`Crowd::home`] and
    /// [Going home](crate::crowd#going-home). `Coord::MAX` turns going home
    /// off.
    pub home_reach: Coord,
    /// How many ticks in a row a unit that is away from home waits, with no
    /// unit on its way within `home_quiet_reach` of it, before it goes back.
    /// Units that are going home themselves do not count, so that two of them
    /// do not keep each other waiting. `u32::MAX` makes it wait for ever.
    pub home_quiet: u32,
    /// How near, in millimetres between centres, a unit on its way must be to
    /// a unit that waits to go home to keep it waiting. No more than `reach`,
    /// which is as far as units look at each other.
    pub home_quiet_reach: Coord,
    /// How many ticks a unit that is going home may go without getting nearer
    /// home by `follow.arrive_reach` before it gives up and takes the place
    /// it is at for its home. A member of a band first tries to swap homes
    /// with a mate (see `home_swaps`), and, if its group has not arrived,
    /// tries again later instead of giving up.
    pub home_patience: u32,
    /// How many ticks a unit of a band that is going home may go without
    /// getting nearer home by `follow.arrive_reach` before it tries to swap
    /// homes with a mate; it tries again when it would give up. A number of
    /// `home_patience` or more makes it try only then.
    pub home_swap_after: u32,
    /// The most swaps of homes that a unit takes part in between the time its
    /// home was set (by arriving, by [`place`](Crowd::place) or by giving up)
    /// and the next time it is set, so that a chain of swaps ends. 0 turns
    /// swapping off. See [Going home](crate::crowd#going-home).
    pub home_swaps: u8,
}

/// The walls a unit's list has room for to begin with.
const WALLS_ROOM: usize = 64;

impl Default for CrowdSettings {
    /// Neighbours within 8 m, the nearest 6 of them; walls within 6 m
    /// fetched every 16 ticks, the nearest 8 of them (Detour's counts); half
    /// of an overlap removed each tick; a unit goes home when it is more than
    /// 300 mm from it and no unit on its way has been within 4 m of it for 20
    /// ticks (1 s), asks a mate of its band and layer to swap homes after 20
    /// ticks (1 s)
    /// of getting no nearer (at most 8 swaps), and gives up after 200 ticks
    /// (10 s) of getting no nearer.
    /// A unit is stalled after 100 ticks
    /// (5 s at 20 ticks a second) without 500 mm of progress, not the 40 of a
    /// unit on its own: in a crowd a unit can wait that long for others to
    /// pass, and a unit that is called stalled stops, and is then in the way.
    fn default() -> Self {
        Self {
            follow: FollowSettings {
                stall_ticks: 100,
                ..FollowSettings::default()
            },
            avoid: AvoidSettings::default(),
            reach: 8000,
            max_neighbours: 6,
            wall_reach: 6000,
            max_walls: 8,
            wall_refresh: 16,
            stiffness: 500,
            home_reach: 300,
            home_quiet: 20,
            home_quiet_reach: 4000,
            home_patience: 200,
            home_swap_after: 20,
            home_swaps: 8,
        }
    }
}

/// Something a crowd noticed in a tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Event {
    /// A unit passed a corner of its route, or skipped one it could see
    /// past. `index` is the place of the corner in the route's points.
    Corner {
        /// The unit.
        agent: AgentId,
        /// The corner.
        index: usize,
    },
    /// A unit is within reach of the end of its route, once for each route.
    /// A unit that goes back home afterwards (see [`Crowd::home`]) does not
    /// say it again.
    Arrived(AgentId),
    /// A unit has made no progress along its route for too long: a wall, a
    /// crowd or too little speed. Plan again, from the unit's own place
    /// ([`AgentView::at`]) with [`find_path_between`](NavMesh::find_path_between).
    Stalled(AgentId),
    /// A unit has left its route: it cannot see the corner it steers for and
    /// is further than [`FollowSettings::lost_reach`] from the route. Or its
    /// route is shown to be cut: it cannot see the corner, and straight walks
    /// show that no way leads to it and that some way is cut (a wall was laid
    /// across the route, say; see [`Follow::update`]). Plan again, from the
    /// unit's own place ([`AgentView::at`]) with
    /// [`find_path_between`](NavMesh::find_path_between). A unit that is
    /// pushed off its route by a crowd, and is nearer than that, and cannot
    /// tell that the route is cut, goes on, and is [`Stalled`](Event::Stalled)
    /// if it gets nowhere. So does one on the first stretch of a route that
    /// cannot be walked, until it has seen its point.
    NeedsRoute(AgentId),
    /// Every member still in a group has arrived. The group is dissolved. It
    /// comes after the events of the units, groups in ascending id order.
    GroupArrived(GroupId),
}

/// What a unit is doing, as a game reads it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AgentView {
    /// Where it is.
    pub at: Location,
    /// How far it moved last tick, in micrometres. A push by another unit is
    /// not part of it.
    pub velocity: Velocity,
    /// The way it faces.
    pub heading: Angle,
    /// The speed it was commanded last tick, in micrometres a tick.
    pub speed: u32,
    /// Where its route stands, or `None` if it has no route.
    pub status: Option<Status>,
    /// The point of its route it is steering for, while it is
    /// [`Moving`](Status::Moving).
    pub next_corner: Option<Point>,
    /// The group it moves with, if it is in one. See
    /// [`move_group`](Crowd::move_group).
    pub group: Option<GroupId>,
}

/// One unit of a crowd.
#[derive(Clone, Debug)]
struct Agent {
    id: AgentId,
    spec: AgentSpec,
    mover: Mover,
    follow: Option<Follow>,
    /// The walls round where the unit was when it last fetched them.
    walls: Vec<(Point, Point)>,
    /// Where it was then.
    walls_at: Point,
    /// Whether `walls` can be used.
    walls_valid: bool,
    /// For how many ticks it has been held up: on its way, but going slowly.
    /// Never more than `settings.avoid.patience`.
    waited: u32,
    /// The group it is in, if any.
    group: Option<GroupId>,
    /// The spot it was given with its group, which means something only
    /// while `group` is `Some`.
    spot: Option<Location>,
    /// The most speed, in micrometres a tick, that its group lets it have:
    /// the slowest member's top speed. `u32::MAX` if it is in no group.
    cap: u32,
    /// Where it goes back to when it has been pushed off, if it has a place.
    home: Option<Point>,
    /// It is away from home, at rest, and waiting for it to be quiet.
    waiting: bool,
    /// It is walking home.
    homing: bool,
    /// For how many ticks no unit on its way, and not walking home, has been
    /// within reach of it, while it is `waiting`.
    quiet: u32,
    /// How near home it has got on this walk, in millimetres.
    home_best: i64,
    /// For how many ticks it has got no nearer by `arrive_reach`.
    home_idle: u32,
    /// The group it was last sent with, until it is given a route, stopped or
    /// sent with another group: its mates are the units with the same band
    /// that walk on its layer, and it may swap homes with them. It lasts after
    /// the group is gone.
    band: Option<GroupId>,
    /// How many times its home has changed by a swap since it was set.
    swaps: u8,
    /// Whether its home changed by a swap in this tick's swapping.
    swapped: bool,
    /// What it asks for this tick, going home and getting nowhere.
    stuck: Stuck,
}

/// What a unit that is going home and getting nowhere asks for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Stuck {
    /// Nothing: it is getting on, or not going.
    No,
    /// To swap homes with a mate, if one will; otherwise it goes on.
    Swap,
    /// To swap homes with a mate, if one will; otherwise to take the place it
    /// is at for its home.
    GiveUp,
}

impl Agent {
    /// Whether it is a member of a group that has arrived, and is not going
    /// back to its spot: it holds its spot.
    fn holds(&self) -> bool {
        self.group.is_some()
            && !self.homing
            && self.follow.as_ref().map(Follow::status) == Some(Status::Arrived)
    }

    /// What it can do now: its own limits, with a top speed no more than its
    /// group's.
    fn limits(&self) -> Kinematics {
        Kinematics {
            top_speed: self.spec.limits.top_speed.min(self.cap),
            ..self.spec.limits
        }
    }

    /// Whether it is on a route that is still [`Moving`](Status::Moving).
    fn on_its_way(&self) -> bool {
        self.follow
            .as_ref()
            .is_some_and(|follow| follow.status() == Status::Moving)
    }

    /// Step 1, for one unit: whether it is away from home and waiting for it
    /// to be quiet, and whether it is on its way home, this tick.
    ///
    /// A unit at rest with a home that is more than `home_reach` from it
    /// waits, and once it has had `home_quiet` quiet ticks, and sees home,
    /// goes. It goes until it is within `arrive_reach` of home, or it has got
    /// no nearer by that for `home_patience` ticks, when it asks to swap homes
    /// with a mate or take the place it is at for its home (see
    /// [`swap_homes`]), or it loses sight of home, when it waits again.
    fn decide_home(&mut self, settings: &CrowdSettings, mesh: &NavMesh) {
        self.waiting = false;
        self.swapped = false;
        self.stuck = Stuck::No;
        let Some(home) = self.home.filter(|_| !self.on_its_way()) else {
            self.homing = false;
            self.quiet = 0;
            return;
        };
        let (x, y) = self.mover.exact();
        let (dx, dy) = (
            i128::from(x) - i128::from(home.x) * 1000,
            i128::from(y) - i128::from(home.y) * 1000,
        );
        let apart = dx * dx + dy * dy;
        let within = |reach: Coord| apart <= (i128::from(reach) * 1000).pow(2);
        let arrive = settings.follow.arrive_reach;
        if self.homing {
            if within(arrive) {
                self.homing = false;
                self.quiet = 0;
                return;
            }
            let left = (apart.unsigned_abs().isqrt() / 1000) as i64;
            if left + i64::from(arrive) < self.home_best {
                self.home_best = left;
                self.home_idle = 0;
            } else {
                self.home_idle += 1;
            }
            if self.home_idle >= settings.home_patience {
                self.stuck = Stuck::GiveUp;
            } else {
                if self.band.is_some() && self.home_idle == settings.home_swap_after {
                    self.stuck = Stuck::Swap;
                }
                if mesh.line_of_sight(self.mover.at, home).is_none() {
                    self.homing = false;
                    self.waiting = true;
                }
            }
        } else if !within(settings.home_reach) {
            self.waiting = true;
            if self.quiet >= settings.home_quiet
                && mesh.line_of_sight(self.mover.at, home).is_some()
            {
                self.homing = true;
                self.waiting = false;
                self.home_best = (apart.unsigned_abs().isqrt() / 1000) as i64;
                self.home_idle = 0;
            }
        } else {
            self.quiet = 0;
        }
    }
}

/// A set of units that move together: see [`Crowd::move_group`].
#[derive(Clone, Debug)]
struct Group {
    id: GroupId,
    /// The members, in ascending id order.
    members: Vec<AgentId>,
    /// How many members have not arrived, as of the last tick's count.
    waiting: u32,
}

/// What the other units see of one, at the start of a tick.
#[derive(Clone, Copy, Debug)]
struct Body {
    at: (i64, i64),
    velocity: Velocity,
    radius: Coord,
    weight: u16,
    /// It is on its way, or going home: units at rest near it have to see
    /// where it is going.
    active: bool,
    /// It is going home, so it is not traffic to a unit that waits to go.
    homing: bool,
    /// It is at rest in its place: it has a home, and is within reach of it.
    /// A unit going home goes round it, and does not push it off.
    settled: bool,
}

/// Points sorted into square cells by counting sort, so that the points near
/// one are found without looking at all of them.
#[derive(Clone, Debug, Default)]
struct Grid {
    origin: (i64, i64),
    side: i64,
    columns: i64,
    rows: i64,
    /// Where each cell's points start in `items`, and one more for the end.
    start: Vec<u32>,
    /// The points, cell by cell, each cell in ascending order.
    items: Vec<u32>,
    /// The cell of each point.
    cell: Vec<u32>,
}

impl Grid {
    /// Sorts `points` into cells at least `side` wide. The cells grow if the
    /// points are spread so thin that there would be many more cells than
    /// points; each cell is then a power of two times as wide.
    fn build(&mut self, points: &[(i64, i64)], side: i64) {
        let first = points.first().copied().unwrap_or((0, 0));
        let (mut low, mut high) = (first, first);
        for &(x, y) in points {
            low = (low.0.min(x), low.1.min(y));
            high = (high.0.max(x), high.1.max(y));
        }
        let cap = (4 * points.len() as i128).max(64);
        let mut side = side.max(1);
        let size = |side: i64| {
            (
                i128::from((high.0 - low.0) / side + 1),
                i128::from((high.1 - low.1) / side + 1),
            )
        };
        while {
            let (columns, rows) = size(side);
            columns * rows > cap
        } {
            side *= 2;
        }
        let (columns, rows) = size(side);
        self.origin = low;
        self.side = side;
        self.columns = columns as i64;
        self.rows = rows as i64;
        let cells = (columns * rows) as usize;
        self.start.clear();
        self.start.resize(cells + 1, 0);
        self.cell.clear();
        for &(x, y) in points {
            let cell = ((y - low.1) / side) * self.columns + (x - low.0) / side;
            self.cell.push(cell as u32);
            self.start[cell as usize + 1] += 1;
        }
        for c in 0..cells {
            self.start[c + 1] += self.start[c];
        }
        self.items.clear();
        self.items.resize(points.len(), 0);
        // Fill each cell from its start, so points stay in ascending order.
        // `start[c]` counts up to the start of the next cell and is put back
        // afterwards.
        for (i, &cell) in self.cell.iter().enumerate() {
            let slot = &mut self.start[cell as usize];
            self.items[*slot as usize] = i as u32;
            *slot += 1;
        }
        for c in (1..=cells).rev() {
            self.start[c] = self.start[c - 1];
        }
        self.start[0] = 0;
    }

    /// Calls `visit` with every point in the nine cells round point `i`'s,
    /// that one included, cell by cell.
    fn around(&self, i: usize, mut visit: impl FnMut(usize)) {
        let cell = i64::from(self.cell[i]);
        let (column, row) = (cell % self.columns, cell / self.columns);
        for y in (row - 1).max(0)..=(row + 1).min(self.rows - 1) {
            for x in (column - 1).max(0)..=(column + 1).min(self.columns - 1) {
                let at = (y * self.columns + x) as usize;
                for &j in &self.items[self.start[at] as usize..self.start[at + 1] as usize] {
                    visit(j as usize);
                }
            }
        }
    }
}

/// Working memory, kept between ticks so that a tick allocates nothing once
/// these have grown.
#[derive(Clone, Debug, Default)]
struct Scratch {
    bodies: Vec<Body>,
    points: Vec<(i64, i64)>,
    grid: Grid,
    /// Candidate neighbours of one unit: squared distance and place.
    near: Vec<(i64, u32)>,
    neighbours: Vec<Neighbour>,
    walls: Vec<(Point, Point)>,
    chosen: Vec<Velocity>,
    /// Which units that are not active have an active one within reach.
    disturbed: Vec<bool>,
    pushes: Vec<(i64, i64)>,
}

/// Makes `list` able to hold `most` items without growing.
fn room<T>(list: &mut Vec<T>, most: usize) {
    if list.capacity() < most {
        list.reserve(most - list.len());
    }
}

impl Scratch {
    /// Gives every list room for `units` units at once, so that the first
    /// tick in which a unit that was at rest sets out (and so needs the grid,
    /// the neighbours and the rest) does not allocate after the others have
    /// stopped doing so. A no-op once they have grown.
    fn reserve(&mut self, units: usize, settings: &CrowdSettings) {
        room(&mut self.bodies, units);
        room(&mut self.points, units);
        room(&mut self.near, units);
        room(&mut self.chosen, units);
        room(&mut self.disturbed, units);
        room(&mut self.pushes, units);
        room(&mut self.neighbours, usize::from(settings.max_neighbours));
        room(&mut self.walls, usize::from(settings.max_walls));
        // The grid has at most four cells for each unit, or 64, and one more.
        room(&mut self.grid.start, 4 * units.max(16) + 1);
        room(&mut self.grid.items, units);
        room(&mut self.grid.cell, units);
    }
}

/// Many units on routes, steering round each other.
///
/// Add units, give them routes, and call [`tick`](Crowd::tick) once a tick.
/// See the [module](self) for what a tick does. A crowd is `Clone`, so a
/// snapshot of one carries on exactly as the original would.
#[derive(Clone, Debug)]
pub struct Crowd {
    settings: CrowdSettings,
    /// In ascending id order.
    agents: Vec<Agent>,
    /// In ascending id order.
    groups: Vec<Group>,
    next_id: u32,
    next_group: u32,
    ticks: u64,
    scratch: Scratch,
}

impl Crowd {
    /// An empty crowd.
    pub fn new(settings: CrowdSettings) -> Self {
        Self {
            settings,
            agents: Vec::new(),
            groups: Vec::new(),
            next_id: 0,
            next_group: 0,
            ticks: 0,
            scratch: Scratch::default(),
        }
    }

    /// Adds a unit standing at `at`, facing `heading`, with no route. Ids go
    /// 0, 1, 2 and so on and are never reused. Where it stands is its
    /// [home](Crowd::home).
    pub fn add(&mut self, spec: AgentSpec, at: Location, heading: Angle) -> AgentId {
        let id = AgentId(self.next_id);
        self.next_id = self
            .next_id
            .checked_add(1)
            .expect("a crowd cannot hold more than 2^32 units over its life");
        self.agents.push(Agent {
            id,
            spec,
            mover: Mover::new(at, heading),
            follow: None,
            walls: Vec::new(),
            walls_at: at.point,
            walls_valid: false,
            waited: 0,
            group: None,
            spot: None,
            cap: u32::MAX,
            home: Some(at.point),
            waiting: false,
            homing: false,
            quiet: 0,
            home_best: 0,
            home_idle: 0,
            band: None,
            swaps: 0,
            swapped: false,
            stuck: Stuck::No,
        });
        id
    }

    fn slot(&self, id: AgentId) -> Option<usize> {
        self.agents.binary_search_by_key(&id, |a| a.id).ok()
    }

    /// Takes a unit out of the crowd. Returns whether it was there.
    pub fn remove(&mut self, id: AgentId) -> bool {
        match self.slot(id) {
            Some(slot) => {
                self.leave(slot);
                self.agents.remove(slot);
                true
            }
            None => false,
        }
    }

    /// Gives a unit a route, in place of any it had. Its sight checks are
    /// staggered by its id, as [`Follow::with_stagger`] does. A unit in a
    /// group leaves it, and its band: see [`move_group`](Crowd::move_group). The unit has no
    /// [home](Crowd::home) until it arrives. Returns whether the unit is in the
    /// crowd.
    pub fn set_route(&mut self, id: AgentId, route: Follow) -> bool {
        let Some(slot) = self.slot(id) else {
            return false;
        };
        self.leave(slot);
        self.agents[slot].follow = Some(route.with_stagger(id.0));
        self.agents[slot].home = None;
        self.agents[slot].band = None;
        true
    }

    /// Drops a unit's route. It brakes to a halt, and from then on is at
    /// rest: it gives way to others that come near it, in proportion to its
    /// weight, and has no [home](Crowd::home) to go back to. A unit in a group
    /// leaves it, and its band: see [`move_group`](Crowd::move_group). Returns
    /// whether the unit is in the crowd.
    pub fn stop(&mut self, id: AgentId) -> bool {
        let Some(slot) = self.slot(id) else {
            return false;
        };
        self.leave(slot);
        self.agents[slot].follow = None;
        self.agents[slot].home = None;
        self.agents[slot].band = None;
        true
    }

    /// Puts a unit somewhere else: the game moved it by its own rules. See
    /// [`Mover::place`]. The route is kept, and reports
    /// [`NeedsRoute`](Event::NeedsRoute) if the unit is further than
    /// [`FollowSettings::lost_reach`] from it and cannot see where it was
    /// going, or if it is nearer and cannot see where it was going and
    /// straight walks show that the route is cut (see [`Follow::update`]). The
    /// place is the unit's [home](Crowd::home), until a route that it is on
    /// arrives.
    /// Returns whether the unit is in the crowd.
    pub fn place(&mut self, id: AgentId, at: Location) -> bool {
        let Some(slot) = self.slot(id) else {
            return false;
        };
        let agent = &mut self.agents[slot];
        agent.mover.place(at);
        agent.walls_valid = false;
        agent.home = Some(at.point);
        agent.swaps = 0;
        true
    }

    /// Says that obstacles were laid or lifted on any mesh: every unit
    /// fetches its walls again on the next tick.
    ///
    /// Call it after any such edit, obstacles of every kind, cost areas
    /// included. A cost area takes no ground away and makes no wall, but it
    /// cuts the polygons it lies on into pieces, and the walls of a unit are
    /// the edges of pieces: a wall that runs beside a cost area is reported in
    /// stretches that end at its border, and a list that was fetched before
    /// the area was laid is the same wall in other stretches. The crowd keeps
    /// nothing else that depends on how the ground is cut: a unit's place, its
    /// home and its spot are polygon ids and points, and a [`Follow`] keeps
    /// points and indices into its own route. So a crowd that is not told is
    /// not wrong, but it keeps walls that a fresh fetch would not give, and
    /// takes them from the nearest `max_walls` of the stretches it has.
    pub fn obstacles_changed(&mut self) {
        for agent in &mut self.agents {
            agent.walls_valid = false;
        }
    }

    /// Moves units as one group: one route for all of them, at the speed of
    /// the slowest, each ending on a spot of its own. Returns the id of the
    /// group, or `None`, changing nothing, if `members` is empty, names a unit
    /// twice or a unit that is not in the crowd, or if `spots` is not as long
    /// as `members`. Group ids go 0, 1, 2 and so on and are never reused.
    ///
    /// `route` is one route for the whole group, from near the members to the
    /// goal, as [`find_path`](NavMesh::find_path) gives from one of them.
    /// `spots[k]` is the spot of `members[k]`: the caller finds them with
    /// [`spots_round`](NavMesh::spots_round) and says who takes which with
    /// [`assign`](crate::assign). `meshes[spec.layer]` is the ground each
    /// member walks on, as for [`tick`](Crowd::tick), and is used to see
    /// whether a member can see the route. The mesh is needed here, and not
    /// only at each tick, because a member is given its own route now.
    ///
    /// Each member gets a [`Follow`] through its own place, then the points of
    /// `route` after the first, with the last of them, the goal, followed by
    /// its own spot. A route skips corners that are in sight, goal included,
    /// so a member heads for its spot as soon as it can see it, and the members
    /// fan out to their spots instead of all passing through the goal. Sight
    /// here never steps onto ground that costs more than the ground it steps
    /// from (see [`Follow::update`]), so a member on ordinary ground does not
    /// cut across a cost area, and one inside a cost area sees all of it and
    /// out onto cheaper ground. A member that cannot see the route's second
    /// point from where it stands (for a route of one point, the point itself)
    /// first walks to the route's start, by
    /// [`find_path_between`](NavMesh::find_path_between); if there is no way to
    /// the start, it heads for the second point as it is, and its route reports
    /// what is wrong. A member that can see the second point, but only by a
    /// walk that steps up onto ground that costs more than the ground it steps
    /// from, is not sent to the start: it gets its own route to the second
    /// point by [`find_path_between`](NavMesh::find_path_between), which goes
    /// round that ground where that is cheaper, and then follows the rest of
    /// the route; if there is no route, it heads for the second point as it
    /// is. Any route a member had is replaced.
    ///
    /// The members move at the same speed: none goes faster than the slowest
    /// member's `top_speed`, in its steering ([`Follow::want`] and
    /// [`avoid::choose`]) and in its step ([`Mover::step`]). Its acceleration,
    /// braking and turn stay its own, so a member that was going faster slows
    /// down at its own rate. When a member leaves the group, the rest take the
    /// speed of the slowest of those left.
    ///
    /// Members steer round each other as they steer round any unit. A member
    /// that has arrived holds its spot against a mate that has not in
    /// separation (the one still walking, or going back to its spot, takes the
    /// whole push), but in avoidance it gives way like any unit at rest, so
    /// that when the group has arrived its members can be a few metres from
    /// their spots. A member's spot is its [home](Crowd::home) once it has
    /// arrived, and a member that is more than `home_reach` from it goes back
    /// when it is quiet, with its status still [`Arrived`](Status::Arrived)
    /// and no event, also after the group is dissolved; see [Going
    /// home](crate::crowd#going-home) in the module docs for what that gets
    /// and what it does not. A member keeps the group as its *band* until it
    /// is given a route, stopped, or sent with another group, also after the
    /// group is dissolved, and when the group is gone a member that cannot
    /// get back to its spot, which a mate has closed in, may swap homes with
    /// a mate of its band that walks on its layer, so it may end on another
    /// member's spot, of its own layer.
    ///
    /// A member leaves its group, and so this one, when it is given its own
    /// route ([`set_route`](Crowd::set_route)), is [`stop`](Crowd::stop)ped, is
    /// [`remove`](Crowd::remove)d, or is put in another group. A member that
    /// has arrived stays in the group, and is still in it until every member
    /// has arrived; then the crowd says [`Event::GroupArrived`] and the group
    /// is dissolved. A group that is left with no members is dissolved without
    /// the event. A member that reports [`Event::Stalled`] or
    /// [`Event::NeedsRoute`] stays in the group, which is then not done: the
    /// game can give the group a new route with another call of this method,
    /// for the same members, with a new route and new spots, or give that
    /// member a route to its [`spot`](Crowd::spot) with
    /// [`set_member_route`](Crowd::set_member_route), which keeps it in the
    /// group.
    ///
    /// The one route is for members that all walk on the same ground. A route
    /// is found on one mesh, and a mesh is one class of unit's ground: a thing
    /// that blocks small units and not large ones is laid on the small mesh
    /// only, and large units need gaps that small ones do not. A group of more
    /// than one class (members whose `layer` differs) would follow a route
    /// that is wrong for all but one class, so send it with
    /// [`move_group_by_layer`](Crowd::move_group_by_layer), which takes a
    /// route for each layer and makes the same group.
    ///
    /// # Panics
    ///
    /// If a member's layer is not in `meshes`.
    pub fn move_group(
        &mut self,
        meshes: &[&NavMesh],
        members: &[AgentId],
        route: Path,
        spots: &[Location],
    ) -> Option<GroupId> {
        self.send_group("move_group", meshes, members, spots, |_| Some(&route))
    }

    /// Moves units as one group, with a route for each layer: for a group of
    /// more than one class of unit, each class on its own mesh. Everything
    /// that [`move_group`](Crowd::move_group) says of a group holds here: it is
    /// one group, with one [`GroupId`], one band, the speed of the slowest
    /// member of all the classes, and one [`Event::GroupArrived`], which comes
    /// once every member of every class has arrived.
    ///
    /// So a member that has arrived holds its spot against a mate of any
    /// class that has not (see [`move_group`](Crowd::move_group)): a light
    /// member in its spot is not pushed off it by a heavier mate that is still
    /// walking, where a unit of another group, or of none, pushes it by
    /// weight. A member swaps homes only with a mate of its own layer, once the
    /// group is gone, because a home is a point and a point of one layer's
    /// ground need not be ground of another's.
    ///
    /// `routes` says, for a layer, the route of the members that walk on it:
    /// `(layer, route)`, each found on `meshes[layer]` as
    /// [`find_path`](NavMesh::find_path) gives from one of those members.
    /// `spots[k]` is the spot of `members[k]`, and is a place on that member's
    /// own mesh. A member follows the route of its own layer exactly as a
    /// member follows `route` in [`move_group`](Crowd::move_group): through
    /// its own place, then the points of its layer's route after the first,
    /// then its own spot, and a member that cannot see the route's second
    /// point first walks to the route's start, over its own mesh. Nothing of
    /// another layer's route is used for it.
    ///
    /// Returns the id of the group, or `None`, changing nothing, in every case
    /// where [`move_group`](Crowd::move_group) does (`members` is empty, names
    /// a unit twice or a unit that is not in the crowd, or `spots` is not as
    /// long as `members`), and also if a member's layer has no route in
    /// `routes`, or `routes` names a layer twice, whether or not a member
    /// walks on it. A layer in `routes` that no member walks on is not an
    /// error: its route is not used.
    ///
    /// To make the spots of a group of two classes, find them on the mesh of
    /// the widest class with [`spots_round`](NavMesh::spots_round), share them
    /// out with [`assign`](crate::assign), and move the spot of each member of
    /// a narrower class onto its own mesh with
    /// [`nearest`](NavMesh::nearest). The widest class has the least ground,
    /// so its spots are, as a rule, on the ground of the narrower ones; where
    /// a thing blocks the narrower class only, the spot moves off it.
    ///
    /// # Panics
    ///
    /// If a member's layer is not in `meshes`. A call that returns `None` for
    /// any of the reasons above does so first: it panics only if it would
    /// otherwise have made the group.
    pub fn move_group_by_layer(
        &mut self,
        meshes: &[&NavMesh],
        members: &[AgentId],
        routes: &[(u16, Path)],
        spots: &[Location],
    ) -> Option<GroupId> {
        for (k, (layer, _)) in routes.iter().enumerate() {
            if routes[..k].iter().any(|(earlier, _)| earlier == layer) {
                return None;
            }
        }
        self.send_group("move_group_by_layer", meshes, members, spots, |layer| {
            routes
                .iter()
                .find(|(named, _)| *named == layer)
                .map(|(_, route)| route)
        })
    }

    /// Makes the group of [`move_group`](Crowd::move_group) and
    /// [`move_group_by_layer`](Crowd::move_group_by_layer), which differ only
    /// in the route a member follows: `route_for(layer)` is the route of the
    /// members that walk on `layer`, or `None` if there is none, which refuses
    /// the group. `call` names the method for the message of a panic.
    fn send_group<'r>(
        &mut self,
        call: &str,
        meshes: &[&NavMesh],
        members: &[AgentId],
        spots: &[Location],
        route_for: impl Fn(u16) -> Option<&'r Path>,
    ) -> Option<GroupId> {
        if members.is_empty() || spots.len() != members.len() {
            return None;
        }
        // Where each member is, and where it is to go.
        let mut chosen: Vec<(usize, Location)> = Vec::with_capacity(members.len());
        for (&id, &spot) in members.iter().zip(spots) {
            chosen.push((self.slot(id)?, spot));
        }
        // The places of the members, in ascending order, which is also the
        // order of their ids.
        let mut slots: Vec<usize> = chosen.iter().map(|&(slot, _)| slot).collect();
        slots.sort_unstable();
        if slots.windows(2).any(|pair| pair[0] == pair[1]) {
            return None;
        }
        // A member whose layer has no route refuses the group.
        if slots
            .iter()
            .any(|&slot| route_for(self.agents[slot].spec.layer).is_none())
        {
            return None;
        }
        for &slot in &slots {
            let agent = &self.agents[slot];
            assert!(
                usize::from(agent.spec.layer) < meshes.len(),
                "unit {} walks on layer {}, but {call} was given {} meshes",
                agent.id.0,
                agent.spec.layer,
                meshes.len()
            );
        }

        for &slot in &slots {
            self.leave(slot);
        }
        let id = GroupId(self.next_group);
        self.next_group = self
            .next_group
            .checked_add(1)
            .expect("a crowd cannot make more than 2^32 groups over its life");
        for &(slot, spot) in &chosen {
            let agent = &mut self.agents[slot];
            let mesh = meshes[usize::from(agent.spec.layer)];
            let route = route_for(agent.spec.layer).expect("a route for the layer, checked above");
            let route = member_route(mesh, agent.mover.at, route, spot.point);
            agent.follow = Some(route.with_stagger(agent.id.0));
            agent.home = None;
            agent.group = Some(id);
            agent.band = Some(id);
            agent.spot = Some(spot);
        }
        let members: Vec<AgentId> = slots.iter().map(|&slot| self.agents[slot].id).collect();
        limit(&mut self.agents, &members);
        self.groups.push(Group {
            id,
            members,
            waiting: 0,
        });
        Some(id)
    }

    /// The group a unit is in, if it is in the crowd and in a group.
    pub fn group_of(&self, id: AgentId) -> Option<GroupId> {
        self.slot(id).and_then(|slot| self.agents[slot].group)
    }

    /// The spot a unit was given when it was sent with its group, if it is in
    /// one. A game that wants a new route for one member, because it stalled
    /// or lost its way, plans one from where the member is ([`AgentView::at`])
    /// to this spot with [`find_path_between`](NavMesh::find_path_between) and
    /// gives it with [`set_member_route`](Crowd::set_member_route). It is
    /// always the spot that was given: members swap homes (see [Going
    /// home](crate::crowd#going-home)) only when their group has arrived and
    /// is gone, and then this is `None`.
    pub fn spot(&self, id: AgentId) -> Option<Location> {
        let agent = &self.agents[self.slot(id)?];
        agent.group.and(agent.spot)
    }

    /// Gives a member of a group a new route, which should end at its
    /// [`spot`](Crowd::spot), in place of the one it has. Unlike
    /// [`set_route`](Crowd::set_route) the unit stays in its group, so it
    /// keeps the group's speed, and the group is not done until it has
    /// arrived. The unit has no [home](Crowd::home) until it arrives, and then
    /// its spot is. Returns whether the unit is in the crowd and in a group; if
    /// not, nothing is changed.
    pub fn set_member_route(&mut self, id: AgentId, route: Path) -> bool {
        let Some(slot) = self.slot(id) else {
            return false;
        };
        let agent = &mut self.agents[slot];
        if agent.group.is_none() {
            return false;
        }
        agent.follow = Some(Follow::new(route).with_stagger(id.0));
        agent.home = None;
        true
    }

    /// Where a unit goes back to if it is pushed off: the place it was added
    /// at or [`place`](Crowd::place)d at, or the end of the last route that
    /// it arrived at (its goal, or its spot for a member of a group), or the
    /// place it gave up trying to get back to; for a unit of a band, also the
    /// home of a mate that it swapped with (see [Going
    /// home](crate::crowd#going-home)), so after a group has arrived a
    /// member's home can be another member's spot. `None` for a unit that has
    /// been given a route, [`stop`](Crowd::stop)ped, or reported
    /// [`Event::Stalled`] or [`Event::NeedsRoute`] since, or is not in the
    /// crowd. See [`CrowdSettings::home_reach`].
    pub fn home(&self, id: AgentId) -> Option<Point> {
        self.agents[self.slot(id)?].home
    }

    /// The members of a group, in ascending id order, if there is such a
    /// group: it has not arrived, or been disbanded, or lost all its members.
    pub fn members(&self, group: GroupId) -> Option<&[AgentId]> {
        let at = self.groups.binary_search_by_key(&group, |g| g.id).ok()?;
        Some(&self.groups[at].members)
    }

    /// Dissolves a group. Its members keep their routes, and their speeds are
    /// their own again. There is no [`Event::GroupArrived`] for it. Returns
    /// whether there was such a group.
    pub fn disband(&mut self, group: GroupId) -> bool {
        let Ok(at) = self.groups.binary_search_by_key(&group, |g| g.id) else {
            return false;
        };
        let group = self.groups.remove(at);
        for id in group.members {
            if let Some(slot) = self.slot(id) {
                let agent = &mut self.agents[slot];
                agent.group = None;
                agent.cap = u32::MAX;
            }
        }
        true
    }

    /// Takes the unit in `slot` out of its group, if it is in one. The group
    /// ends if it has no member left, and the members that are left take the
    /// top speed of the slowest of them.
    fn leave(&mut self, slot: usize) {
        let Self { agents, groups, .. } = self;
        let agent = &mut agents[slot];
        let Some(group) = agent.group.take() else {
            return;
        };
        agent.cap = u32::MAX;
        let id = agent.id;
        let at = groups
            .binary_search_by_key(&group, |g| g.id)
            .expect("a unit's group is in the crowd");
        let members = &mut groups[at].members;
        if let Ok(k) = members.binary_search(&id) {
            members.remove(k);
        }
        if members.is_empty() {
            groups.remove(at);
        } else {
            limit(agents, &groups[at].members);
        }
    }

    /// What a unit is doing, if it is in the crowd.
    pub fn agent(&self, id: AgentId) -> Option<AgentView> {
        self.slot(id).map(|slot| self.agents[slot].view())
    }

    /// Every unit, in ascending id order.
    pub fn agents(&self) -> impl Iterator<Item = (AgentId, AgentView)> + '_ {
        self.agents.iter().map(|agent| (agent.id, agent.view()))
    }

    /// How many units there are.
    pub fn len(&self) -> usize {
        self.agents.len()
    }

    /// Whether there are no units.
    pub fn is_empty(&self) -> bool {
        self.agents.is_empty()
    }

    /// How many ticks have been run.
    pub fn tick_count(&self) -> u64 {
        self.ticks
    }

    /// One tick: every unit chooses a velocity, moves, is pushed off any
    /// other it overlaps, and has its route look at where it got to. See the
    /// [module](self) for the order. `events` is cleared and then holds what
    /// happened, in ascending id order.
    ///
    /// `meshes[spec.layer]` is the ground each unit walks on, and must have
    /// the same obstacles laid from one tick to the next unless
    /// [`obstacles_changed`](Crowd::obstacles_changed) says otherwise.
    ///
    /// # Panics
    ///
    /// If a unit's layer is not in `meshes`.
    pub fn tick(&mut self, meshes: &[&NavMesh], events: &mut Vec<Event>) {
        events.clear();
        for agent in &self.agents {
            assert!(
                usize::from(agent.spec.layer) < meshes.len(),
                "unit {} walks on layer {}, but the tick was given {} meshes",
                agent.id.0,
                agent.spec.layer,
                meshes.len()
            );
        }
        let Self {
            settings,
            agents,
            groups,
            ticks,
            scratch,
            ..
        } = self;

        scratch.reserve(agents.len(), settings);
        snapshot(settings, agents, scratch, meshes);
        neighbours_and_quiet(settings, agents, scratch);
        choose_velocities(settings, agents, scratch, meshes, *ticks);

        // Step.
        for (agent, &want) in agents.iter_mut().zip(&scratch.chosen) {
            let mesh = meshes[usize::from(agent.spec.layer)];
            agent.mover.step(mesh, &agent.limits(), want);
        }

        separate(settings, agents, scratch, meshes);
        update_routes(settings, agents, meshes, *ticks, events);
        finish_groups(agents, groups, events);
        *ticks += 1;
    }
}

impl Agent {
    fn view(&self) -> AgentView {
        AgentView {
            at: self.mover.at,
            velocity: self.mover.velocity,
            heading: self.mover.heading,
            speed: self.mover.speed,
            status: self.follow.as_ref().map(Follow::status),
            next_corner: self.follow.as_ref().and_then(Follow::next_corner),
            group: self.group,
        }
    }
}

/// Squared distance, in square micrometres, from a unit's exact place to a
/// point.
fn apart_from(at: (i64, i64), point: Point) -> i128 {
    let dx = i128::from(at.0) - i128::from(point.x) * 1000;
    let dy = i128::from(at.1) - i128::from(point.y) * 1000;
    dx * dx + dy * dy
}

/// Step 1, after every unit has decided: the units that are going home and
/// getting nowhere ask to swap homes with a mate of their band. This is the
/// one step in which the order of the units counts: they are taken in
/// ascending id order, and one that swapped is taken by no other that tick.
fn swap_homes(settings: &CrowdSettings, agents: &mut [Agent]) {
    for i in 0..agents.len() {
        if agents[i].stuck == Stuck::No {
            continue;
        }
        let swapped = swap_with_mate(settings, agents, i);
        if !swapped && agents[i].stuck == Stuck::GiveUp {
            let agent = &mut agents[i];
            agent.homing = false;
            agent.quiet = 0;
            // A member whose group has not arrived keeps its home and tries
            // again, for no mate swaps while the group walks.
            if agent.band.is_none() || agent.group.is_none() {
                agent.home = Some(agent.mover.at.point);
                agent.swaps = 0;
            }
        }
    }
}

/// Swaps the home of the unit in `slot`, which is going home and getting
/// nowhere, with a mate's, if there is a mate that it should. Neither is in
/// a group that is still walking, and neither has swapped the most it may.
/// The mate is of the same band and walks on the same layer, is at rest and
/// not going home, has a home, and has not swapped this tick; the unit is
/// nearer to the mate's home than to its own, and the two are, taken together,
/// nearer to their homes after the swap (the squares of the distances sum to
/// less). Of such mates it takes the one whose home is nearest to the unit,
/// then the one nearest to it, then the lowest id. Returns whether it swapped.
///
/// A home is a point, and a point of one layer's ground need not be ground of
/// another layer's: a home beside a wall where a large unit cannot stand, or
/// one inside a thing that blocks small units only. A unit that took the home
/// of a mate of another layer would have no line of sight to it over its own
/// mesh, and would wait for ever (see `Agent::decide_home`). So mates of
/// another layer are not mates for this.
fn swap_with_mate(settings: &CrowdSettings, agents: &mut [Agent], slot: usize) -> bool {
    let unit = &agents[slot];
    let (Some(band), Some(own)) = (unit.band, unit.home) else {
        return false;
    };
    if unit.swaps >= settings.home_swaps || unit.group.is_some() {
        return false;
    }
    let layer = unit.spec.layer;
    let at = unit.mover.exact();
    let own_apart = apart_from(at, own);
    let mut best: Option<((i128, i128), usize)> = None;
    for (j, mate) in agents.iter().enumerate() {
        let Some(theirs) = mate.home else {
            continue;
        };
        if j == slot
            || mate.band != Some(band)
            || mate.spec.layer != layer
            || mate.homing
            || mate.swapped
            || mate.swaps >= settings.home_swaps
            || mate.on_its_way()
            || mate.group.is_some()
        {
            continue;
        }
        let near = apart_from(at, theirs);
        if near >= own_apart {
            continue;
        }
        let there = mate.mover.exact();
        if near + apart_from(there, own) >= own_apart + apart_from(there, theirs) {
            continue;
        }
        let key = (near, apart_from(at, mate.mover.at.point));
        if best.is_none_or(|(kept, _)| key < kept) {
            best = Some((key, j));
        }
    }
    let Some((_, mate)) = best else {
        return false;
    };
    let (low, high) = (slot.min(mate), slot.max(mate));
    let (before, after) = agents.split_at_mut(high);
    let (a, b) = (&mut before[low], &mut after[0]);
    std::mem::swap(&mut a.home, &mut b.home);
    for agent in [a, b] {
        agent.swaps += 1;
        agent.swapped = true;
        agent.homing = false;
        agent.quiet = 0;
        agent.home_best = 0;
        agent.home_idle = 0;
    }
    true
}

/// Step 1: which units are going home, and what each unit looks like to the
/// others.
fn snapshot(
    settings: &CrowdSettings,
    agents: &mut [Agent],
    scratch: &mut Scratch,
    meshes: &[&NavMesh],
) {
    let mut stuck = false;
    for agent in agents.iter_mut() {
        agent.decide_home(settings, meshes[usize::from(agent.spec.layer)]);
        stuck |= agent.stuck != Stuck::No;
    }
    if stuck {
        swap_homes(settings, agents);
    }
    scratch.bodies.clear();
    scratch.bodies.extend(agents.iter().map(|agent| Body {
        at: agent.mover.exact(),
        velocity: agent.mover.velocity,
        radius: agent.spec.limits.radius,
        weight: agent.spec.weight,
        active: agent.on_its_way() || agent.homing,
        homing: agent.homing,
        settled: !agent.on_its_way() && !agent.homing && !agent.waiting && agent.home.is_some(),
    }));
}

/// Step 2, before the units look: the units are put in the grid, if any is on
/// its way, or going home, or waiting to go, and each unit that waits counts
/// a quiet tick if no unit that is on its way, and not going home, is within
/// reach of it, and none otherwise.
fn neighbours_and_quiet(settings: &CrowdSettings, agents: &mut [Agent], scratch: &mut Scratch) {
    let Scratch {
        bodies,
        points,
        grid,
        ..
    } = scratch;
    let any_waiting = agents.iter().any(|agent| agent.waiting);
    if !any_waiting && !bodies.iter().any(|body| body.active) {
        return;
    }
    let reach = (i64::from(settings.reach) * 1000).clamp(0, MOST_REACH);
    let quiet = (i64::from(settings.home_quiet_reach) * 1000).clamp(0, reach);
    points.clear();
    points.extend(bodies.iter().map(|body| body.at));
    grid.build(points, reach);
    if !any_waiting {
        return;
    }
    for (i, agent) in agents.iter_mut().enumerate() {
        if !agent.waiting {
            continue;
        }
        let here = bodies[i].at;
        let mut busy = false;
        grid.around(i, |j| {
            let body = &bodies[j];
            if j != i && body.active && !body.homing {
                let (dx, dy) = (body.at.0 - here.0, body.at.1 - here.1);
                // Each is at most 2^26, so the squares are at most 2^52.
                busy |= dx * dx + dy * dy <= quiet * quiet;
            }
        });
        agent.quiet = if busy {
            0
        } else {
            agent.quiet.saturating_add(1)
        };
    }
}

/// What a tick's choosing shares between units.
struct Round<'a> {
    settings: &'a CrowdSettings,
    meshes: &'a [&'a NavMesh],
    tick: u64,
    /// The reach for neighbours, in micrometres.
    reach: i64,
    /// A quarter of the reach for walls, in millimetres.
    quarter: i64,
    bodies: &'a [Body],
    grid: &'a Grid,
}

/// Steps 2 to 4: each unit on its way finds its neighbours and walls and
/// chooses a velocity. A unit that is at rest and has no unit on its way
/// within reach stands still. The velocities are in `scratch.chosen`, one for
/// each unit.
fn choose_velocities(
    settings: &CrowdSettings,
    agents: &mut [Agent],
    scratch: &mut Scratch,
    meshes: &[&NavMesh],
    tick: u64,
) {
    let Scratch {
        bodies,
        grid,
        near,
        neighbours,
        walls,
        chosen,
        disturbed,
        ..
    } = scratch;
    chosen.clear();
    chosen.resize(agents.len(), Velocity::ZERO);
    if !bodies.iter().any(|body| body.active) {
        return;
    }
    disturbed.clear();
    disturbed.resize(agents.len(), false);
    // No unit has more candidates than there are other units, so this is
    // the last time that `near` can need more room.
    near.clear();
    near.reserve(agents.len());

    let reach = (i64::from(settings.reach) * 1000).clamp(0, MOST_REACH);
    let round = Round {
        settings,
        meshes,
        tick,
        reach,
        quarter: i64::from(settings.wall_reach.max(0)) / 4,
        bodies,
        grid,
    };

    // Units that are active choose first, and say which of the others are
    // near them. Those choose afterwards, to give way if they are in the way:
    // a unit at rest takes its share of the avoidance, as any other does.
    for pass in 0..2 {
        for (i, agent) in agents.iter_mut().enumerate() {
            let wanted = if pass == 0 {
                round.bodies[i].active
            } else {
                !round.bodies[i].active && disturbed[i]
            };
            if wanted {
                chosen[i] = choose_one(&round, i, agent, near, neighbours, walls, disturbed);
            }
        }
    }
}

/// One unit's turn of [`choose_velocities`]: what it would like, and what it
/// chooses among the others and the walls. An active unit marks the units at
/// rest near it in `disturbed`.
fn choose_one(
    round: &Round,
    i: usize,
    agent: &mut Agent,
    near: &mut Vec<(i64, u32)>,
    neighbours: &mut Vec<Neighbour>,
    walls: &mut Vec<(Point, Point)>,
    disturbed: &mut [bool],
) -> Velocity {
    let Round {
        settings,
        meshes,
        tick,
        reach,
        quarter,
        bodies,
        grid,
    } = *round;
    let mesh = meshes[usize::from(agent.spec.layer)];
    let limits = agent.limits();

    // How long it has been held up: the ticks it was on its way, or going
    // home, and went slower than an eighth of its top speed, less those it
    // did not.
    let on_its_way = agent.on_its_way();
    if on_its_way || agent.homing {
        let top = u64::from(limits.top_speed);
        let v = agent.mover.velocity;
        let (vx, vy) = (i64::from(v.x), i64::from(v.y));
        let speed = ((vx * vx + vy * vy) as u64).isqrt();
        agent.waited = if speed * 8 < top {
            (agent.waited + 1).min(settings.avoid.patience)
        } else {
            agent.waited.saturating_sub(1)
        };
    } else {
        agent.waited = 0;
    }

    // Walls, fetched again when it is time.
    // How far it may go before it fetches them again: a quarter of the
    // reach, and for some units a little more, by id, so that units that
    // set out together do not all fetch on the same tick. Even at the
    // most, 7/16 of the reach, what is left of it is more than the walls
    // that matter to avoidance are away.
    let every = u64::from(settings.wall_refresh.max(1));
    let moved = dist_sq(agent.mover.at.point, agent.walls_at);
    let allowed = quarter + quarter / 4 * i64::from(agent.id.0 % 4);
    if !agent.walls_valid
        || moved > allowed * allowed
        || (tick + u64::from(agent.id.0)).is_multiple_of(every)
    {
        // Room for the usual number of walls at once, so that a list does
        // not grow a little at a time.
        agent
            .walls
            .reserve(WALLS_ROOM.saturating_sub(agent.walls.len()));
        mesh.walls_near_into(agent.mover.at, settings.wall_reach, &mut agent.walls);
        agent.walls_at = agent.mover.at.point;
        agent.walls_valid = true;
    }

    // Neighbours: the nearest within reach, ties by id.
    let most_neighbours = usize::from(settings.max_neighbours);
    let active = bodies[i].active;
    near.clear();
    let here = bodies[i].at;
    grid.around(i, |j| {
        if j != i {
            let there = bodies[j].at;
            let (dx, dy) = (there.0 - here.0, there.1 - here.1);
            if dx.abs() <= reach && dy.abs() <= reach {
                // Each is at most 2^26, so the squares are at most 2^52.
                let apart = dx * dx + dy * dy;
                if apart <= reach * reach {
                    near.push((apart, j as u32));
                }
            }
        }
    });
    if near.len() > most_neighbours {
        if most_neighbours > 0 {
            near.select_nth_unstable(most_neighbours - 1);
        }
        near.truncate(most_neighbours);
    }
    near.sort_unstable();
    let homing = agent.homing;
    if active {
        for &(_, j) in near.iter() {
            let body = &bodies[j as usize];
            if !body.active && !(homing && body.settled) {
                disturbed[j as usize] = true;
            }
        }
    }
    neighbours.clear();
    neighbours.extend(near.iter().map(|&(_, j)| {
        let body = &bodies[j as usize];
        Neighbour {
            at: body.at,
            velocity: body.velocity,
            radius: body.radius,
            weight: body.weight,
            // A unit at rest takes its share of the avoidance by weight, as
            // any other does: it gives way. A game that wants one to hold
            // its place makes it heavy.
            standing: homing && body.settled,
        }
    }));

    // Walls: the nearest few.
    let most_walls = usize::from(settings.max_walls);
    let nearest: &[(Point, Point)] = if agent.walls.len() > most_walls {
        avoid::nearest_walls(agent.mover.at.point, &agent.walls, most_walls, walls);
        walls
    } else {
        &agent.walls
    };

    let wish = match (&agent.follow, agent.home) {
        (Some(follow), _) if on_its_way => Wish {
            velocity: follow.want(&agent.mover, &limits),
            left: u32::try_from(follow.left(&agent.mover)).unwrap_or(u32::MAX),
            waited: agent.waited,
        },
        // Straight home, to stop on it: no route, so nothing to allocate.
        (_, Some(home)) if agent.homing => {
            let (velocity, left) = follow::toward(&agent.mover, &limits, home);
            Wish {
                velocity,
                left,
                waited: agent.waited,
            }
        }
        _ => Wish {
            waited: agent.waited,
            ..Wish::of(Velocity::ZERO)
        },
    };
    avoid::choose(
        &agent.mover,
        &limits,
        agent.spec.weight,
        wish,
        neighbours,
        nearest,
        &settings.avoid,
    )
}

/// Step 6: pushes every pair of overlapping units apart.
fn separate(
    settings: &CrowdSettings,
    agents: &mut [Agent],
    scratch: &mut Scratch,
    meshes: &[&NavMesh],
) {
    let Scratch {
        points,
        grid,
        pushes,
        ..
    } = scratch;
    points.clear();
    points.extend(agents.iter().map(|agent| agent.mover.exact()));
    // Two units can only overlap if they are within the two widest radii of
    // each other.
    let widest = agents
        .iter()
        .map(|agent| i64::from(agent.spec.limits.radius.max(0)))
        .max()
        .unwrap_or(0);
    grid.build(points, 2 * widest * 1000);
    pushes.clear();
    pushes.resize(agents.len(), (0, 0));
    let stiffness = u128::from(settings.stiffness.min(1000));

    let mut any = false;
    for i in 0..agents.len() {
        let (a, radius_a) = (points[i], i64::from(agents[i].spec.limits.radius.max(0)));
        grid.around(i, |j| {
            if j <= i {
                return;
            }
            let radius_b = i64::from(agents[j].spec.limits.radius.max(0));
            let together = (radius_a + radius_b) * 1000;
            let (dx, dy) = (a.0 - points[j].0, a.1 - points[j].1);
            if dx.abs() >= together || dy.abs() >= together {
                return;
            }
            let apart = i128::from(dx) * i128::from(dx) + i128::from(dy) * i128::from(dy);
            if apart >= i128::from(together) * i128::from(together) {
                return;
            }
            // The overlap in micrometres, from the distance rounded down, so
            // it is at least a micrometre.
            let distance = apart.unsigned_abs().isqrt() as i64;
            let overlap = (together - distance) as u128;
            let total = overlap * stiffness / 1000;
            // This unit takes its share, in eighths, of the push that the
            // two share by weight; the other unit takes the rest. A member
            // of a group that has arrived holds its spot against a mate that
            // has not: the one still walking takes the whole push.
            let mates = agents[i].group.is_some() && agents[i].group == agents[j].group;
            let k = match (mates, agents[i].holds(), agents[j].holds()) {
                (true, true, false) => 0,
                (true, false, true) => 8,
                _ => avoid::share(agents[i].spec.weight, agents[j].spec.weight) as u128,
            };
            let (mine, theirs) = (total * k / 8, total * (8 - k) / 8);
            let (push_i, push_j) = if distance == 0 {
                // On top of each other: the lower id goes toward -x.
                ((-(mine as i64), 0), (theirs as i64, 0))
            } else {
                // The parts of d are below 2^42 and the push is below 2^42, so
                // the products are below 2^84.
                let along = |part: i64, amount: u128| {
                    (i128::from(part) * amount as i128 / i128::from(distance)) as i64
                };
                (
                    (along(dx, mine), along(dy, mine)),
                    (-along(dx, theirs), -along(dy, theirs)),
                )
            };
            pushes[i] = (pushes[i].0 + push_i.0, pushes[i].1 + push_i.1);
            pushes[j] = (pushes[j].0 + push_j.0, pushes[j].1 + push_j.1);
            any = true;
        });
    }
    if !any {
        return;
    }
    for (agent, &push) in agents.iter_mut().zip(pushes.iter()) {
        if push != (0, 0) {
            let mesh = meshes[usize::from(agent.spec.layer)];
            agent.mover.push(mesh, push);
        }
    }
}

/// Step 7: each route looks at where its unit got to, and says what changed.
fn update_routes(
    settings: &CrowdSettings,
    agents: &mut [Agent],
    meshes: &[&NavMesh],
    tick: u64,
    events: &mut Vec<Event>,
) {
    for agent in agents {
        let Some(follow) = &mut agent.follow else {
            continue;
        };
        let mesh = meshes[usize::from(agent.spec.layer)];
        let before = follow.next_index();
        let status = follow.update(mesh, &agent.mover, &settings.follow, tick);
        for index in before..follow.next_index() {
            events.push(Event::Corner {
                agent: agent.id,
                index,
            });
        }
        match status {
            Some(Status::Arrived) => {
                events.push(Event::Arrived(agent.id));
                // Where the route ended, its goal or its spot, is home.
                let home = follow.points().last().copied();
                agent.home = home;
                agent.swaps = 0;
            }
            Some(Status::Stalled) => {
                events.push(Event::Stalled(agent.id));
                agent.home = None;
            }
            Some(Status::NeedsRoute) => {
                events.push(Event::NeedsRoute(agent.id));
                agent.home = None;
            }
            Some(Status::Moving) | None => {}
        }
    }
}

/// Step 8: a group whose members have all arrived says so, and ends. Groups
/// are taken in ascending id order, so their events are too.
fn finish_groups(agents: &mut [Agent], groups: &mut Vec<Group>, events: &mut Vec<Event>) {
    if groups.is_empty() {
        return;
    }
    for group in groups.iter_mut() {
        group.waiting = 0;
    }
    for agent in agents.iter() {
        if let Some(id) = agent.group {
            let arrived = agent.follow.as_ref().map(Follow::status) == Some(Status::Arrived);
            if !arrived && let Ok(at) = groups.binary_search_by_key(&id, |g| g.id) {
                groups[at].waiting += 1;
            }
        }
    }
    if groups.iter().all(|group| group.waiting > 0) {
        return;
    }
    for group in groups.iter().filter(|group| group.waiting == 0) {
        events.push(Event::GroupArrived(group.id));
    }
    for agent in agents.iter_mut() {
        let Some(id) = agent.group else {
            continue;
        };
        if let Ok(at) = groups.binary_search_by_key(&id, |g| g.id)
            && groups[at].waiting == 0
        {
            agent.group = None;
            agent.cap = u32::MAX;
        }
    }
    groups.retain(|group| group.waiting > 0);
}

/// Gives every one of `members`, which are in the crowd, the top speed of
/// the slowest of them.
fn limit(agents: &mut [Agent], members: &[AgentId]) {
    let place = |agents: &[Agent], id: AgentId| {
        agents
            .binary_search_by_key(&id, |a| a.id)
            .expect("a member of a group is in the crowd")
    };
    let cap = members
        .iter()
        .map(|&id| agents[place(agents, id)].spec.limits.top_speed)
        .min()
        .unwrap_or(u32::MAX);
    for &id in members {
        let at = place(agents, id);
        agents[at].cap = cap;
    }
}

#[cfg(test)]
mod tests {
    //! Swapping homes, on lattices that are built by hand. A game cannot put
    //! a unit somewhere without giving it a new home, and the state to test
    //! is a unit that is away from its home, with the home walled in by
    //! mates, so the tests move a unit with the crowd's own `Mover`.

    use super::*;
    use crate::generate::{Layer, Terrain};

    const CENTRE: Point = Point::new(20_000, 10_000);

    fn p(x: Coord, y: Coord) -> Point {
        Point::new(x, y)
    }

    /// The spots of a square lattice, `2n + 1` across, 1100 mm apart (100 mm
    /// between two units of 1 m): the centre first, then the others row by
    /// row.
    fn lattice(n: Coord) -> Vec<Point> {
        let mut spots = vec![CENTRE];
        for dy in -n..=n {
            for dx in -n..=n {
                if dx != 0 || dy != 0 {
                    spots.push(p(CENTRE.x + 1100 * dx, CENTRE.y + 1100 * dy));
                }
            }
        }
        spots
    }

    /// A lattice of units, each at rest on its own spot and at home there,
    /// and the means to push the first out of it.
    struct Scene {
        mesh: NavMesh,
        crowd: Crowd,
        units: Vec<AgentId>,
        spots: Vec<Point>,
        group: Option<GroupId>,
        events: Vec<Event>,
    }

    impl Scene {
        /// The lattice of `2n + 1` across. With `grouped`, its units are sent
        /// as a group to the spots they are on, so that each arrives at once,
        /// and they are run until the group has arrived and is gone. Without,
        /// they are units of no band.
        fn new(n: Coord, settings: CrowdSettings, grouped: bool) -> Self {
            Self::with_layers(n, settings, grouped, |_| 0)
        }

        /// The same, with unit `k` on layer `layer_of(k)`. The meshes of the
        /// crowd are `[mesh, mesh]`, the one mesh twice, so that only the layer
        /// of a unit differs.
        fn with_layers(
            n: Coord,
            settings: CrowdSettings,
            grouped: bool,
            layer_of: impl Fn(usize) -> u16,
        ) -> Self {
            let mesh = Terrain::new(p(0, 0), 1000, 40, 20)
                .unwrap()
                .generate(&Layer::new(500, 250))
                .unwrap();
            let mut crowd = Crowd::new(settings);
            let spots = lattice(n);
            let spec = AgentSpec {
                layer: 0,
                limits: crate::Kinematics::per_second(500, 5_000, 5_000, 10_000, 6_000, 20),
                weight: 1,
            };
            let units: Vec<AgentId> = spots
                .iter()
                .enumerate()
                .map(|(k, &spot)| {
                    let spec = AgentSpec {
                        layer: layer_of(k),
                        ..spec
                    };
                    crowd.add(spec, mesh.nearest(spot, 0).unwrap(), Angle::ZERO)
                })
                .collect();
            let mut scene = Self {
                mesh,
                crowd,
                units,
                spots,
                group: None,
                events: Vec::new(),
            };
            if grouped {
                let places: Vec<Location> = scene
                    .spots
                    .iter()
                    .map(|&spot| scene.mesh.nearest(spot, 0).unwrap())
                    .collect();
                let route = scene.mesh.find_path_toward(CENTRE, CENTRE, 500).unwrap();
                let group = scene
                    .crowd
                    .move_group(&[&scene.mesh, &scene.mesh], &scene.units, route, &places)
                    .unwrap();
                scene.group = Some(group);
                scene.run(10);
                assert!(
                    scene.events.contains(&Event::GroupArrived(group)),
                    "{:?}",
                    scene.events
                );
                assert!(scene.crowd.members(group).is_none());
                scene.events.clear();
            }
            for (&unit, &spot) in scene.units.iter().zip(&scene.spots) {
                assert_eq!(scene.crowd.home(unit), Some(spot));
            }
            scene
        }

        /// Puts unit `k` where it is 1100 mm outside the lattice, below the
        /// centre, as if it had been pushed there, and leaves its home as it
        /// was.
        fn push_out(&mut self, k: usize, n: Coord) {
            let to = p(CENTRE.x, CENTRE.y - 1100 * (n + 2));
            let at = self.mesh.nearest(to, 0).unwrap();
            let slot = self.crowd.slot(self.units[k]).unwrap();
            self.crowd.agents[slot].mover.place(at);
            self.crowd.agents[slot].walls_valid = false;
        }

        fn run(&mut self, ticks: u32) {
            let mut events = Vec::new();
            for _ in 0..ticks {
                self.crowd.tick(&[&self.mesh, &self.mesh], &mut events);
                self.events.extend(events.iter().copied());
            }
        }

        /// How many units stand within 200 mm of each spot.
        fn on_spots(&self) -> Vec<usize> {
            self.spots
                .iter()
                .map(|&spot| {
                    self.units
                        .iter()
                        .filter(|&&id| dist(self.crowd.agent(id).unwrap().at.point, spot) <= 200)
                        .count()
                })
                .collect()
        }

        fn homes(&self) -> Vec<Option<Point>> {
            self.units.iter().map(|&id| self.crowd.home(id)).collect()
        }

        fn places(&self) -> Vec<Point> {
            self.units
                .iter()
                .map(|&id| self.crowd.agent(id).unwrap().at.point)
                .collect()
        }
    }

    fn dist(a: Point, b: Point) -> i64 {
        crate::geom::dist(a, b)
    }

    /// Runs the scene for `ticks` ticks, and checks on every tick that no
    /// unit has swapped more than `cap` times since its home was set, and
    /// that each swap was between two units of which the one that asked was
    /// nearer to the other's home than to its own, and which were nearer to
    /// their homes together.
    /// Says how many times each unit's home changed, and in which tick the
    /// last change was.
    fn watch(scene: &mut Scene, ticks: u32, cap: u8) -> (Vec<u32>, u32) {
        let mut changes = vec![0; scene.units.len()];
        let mut last = 0;
        for tick in 0..ticks {
            let (homes, places) = (scene.homes(), scene.places());
            scene.run(1);
            let now = scene.homes();
            for (a, home) in now.iter().enumerate() {
                if *home == homes[a] {
                    continue;
                }
                changes[a] += 1;
                last = tick;
                // A swap: another unit's home before is this unit's home now,
                // and the other way round.
                let Some(b) = (0..a)
                    .find(|&b| now[b] == homes[a] && homes[b] == now[a] && now[b] != homes[b])
                else {
                    continue;
                };
                // The two walk on the same layer.
                assert_eq!(
                    scene.crowd.agents[a].spec.layer, scene.crowd.agents[b].spec.layer,
                    "tick {tick}: {a} and {b} swapped homes across layers"
                );
                let (home_a, home_b) = (homes[a].unwrap(), homes[b].unwrap());
                let (own_a, own_b) = (dist(places[a], home_a), dist(places[b], home_b));
                let (other_a, other_b) = (dist(places[a], home_b), dist(places[b], home_a));
                // The unit that asked is nearer to the other's home than to its
                // own.
                assert!(
                    other_a < own_a || other_b < own_b,
                    "tick {tick}: neither of {a} and {b} is nearer to the other's home"
                );
                assert!(
                    other_a * other_a + other_b * other_b < own_a * own_a + own_b * own_b,
                    "tick {tick}: the swap of {a} and {b} does not bring them nearer home"
                );
            }
            for agent in &scene.crowd.agents {
                assert!(agent.swaps <= cap, "tick {tick}: {} swaps", agent.swaps);
            }
        }
        (changes, last)
    }

    /// The homes of the units of `scene`, sorted, are the spots, one each.
    fn homes_are_the_spots(scene: &Scene) -> bool {
        let mut homes: Vec<Point> = scene.homes().into_iter().map(Option::unwrap).collect();
        let mut spots = scene.spots.clone();
        homes.sort_by_key(|point| (point.x, point.y));
        spots.sort_by_key(|point| (point.x, point.y));
        homes == spots
    }

    #[test]
    fn a_member_walled_out_of_its_spot_swaps_homes_and_every_spot_is_filled() {
        let mut scene = Scene::new(1, CrowdSettings::default(), true);
        scene.push_out(0, 1);
        // The state: the centre is empty, closed in by the other eight, and
        // its unit is outside with the centre for its home.
        assert_eq!(scene.on_spots(), [0, 1, 1, 1, 1, 1, 1, 1, 1]);
        assert_eq!(scene.crowd.home(scene.units[0]), Some(CENTRE));
        assert!(
            scene
                .units
                .iter()
                .all(|&id| scene.crowd.group_of(id).is_none())
        );
        // The unit cannot get in. It swaps with a unit that is next to it, and
        // that unit is walled in the same way, and swaps with another, which
        // goes into the centre: two swaps, and 113 ticks.
        let (changes, last) = watch(&mut scene, 600, 8);
        assert_eq!(scene.on_spots(), [1; 9]);
        assert!(homes_are_the_spots(&scene));
        assert_ne!(scene.crowd.home(scene.units[0]), Some(CENTRE));
        assert_eq!(changes.iter().sum::<u32>(), 4, "{changes:?}");
        assert!(last < 200, "the last change was in tick {last}");
        // Nothing was said of it: a unit that goes home keeps its status, and
        // swapping gives a unit no spot to ask for.
        assert!(scene.events.is_empty(), "{:?}", scene.events);
        for &id in &scene.units {
            assert_eq!(scene.crowd.agent(id).unwrap().status, Some(Status::Arrived));
            assert_eq!(scene.crowd.spot(id), None);
        }
    }

    #[test]
    fn with_no_swaps_the_unit_walled_out_gives_up_and_its_spot_stays_empty() {
        let settings = CrowdSettings {
            home_swaps: 0,
            ..CrowdSettings::default()
        };
        let mut scene = Scene::new(1, settings, true);
        scene.push_out(0, 1);
        let (changes, _) = watch(&mut scene, 800, 0);
        assert_eq!(scene.on_spots(), [0, 1, 1, 1, 1, 1, 1, 1, 1]);
        // It gave up once, at the place it was at, and the others kept theirs.
        assert_eq!(changes, [1, 0, 0, 0, 0, 0, 0, 0, 0]);
        let (home, at) = (scene.crowd.home(scene.units[0]).unwrap(), scene.places()[0]);
        assert!(dist(home, at) <= 300, "{home:?} {at:?}");
        assert!(scene.spots.iter().all(|&spot| dist(home, spot) > 800));
    }

    #[test]
    fn units_that_were_sent_alone_never_swap_homes() {
        // The same lattice and the same push, with no group: no unit has a
        // band, and the one that is walled out does what it does with no
        // swaps allowed.
        let mut scene = Scene::new(2, CrowdSettings::default(), false);
        assert!(scene.crowd.agents.iter().all(|agent| agent.band.is_none()));
        scene.push_out(0, 2);
        let (changes, _) = watch(&mut scene, 800, 0);
        let mut want = vec![0; 25];
        want[0] = 1;
        assert_eq!(changes, want);
        let mut on = vec![1; 25];
        on[0] = 0;
        assert_eq!(scene.on_spots(), on);
        assert!(scene.crowd.agents.iter().all(|agent| agent.swaps == 0));
    }

    #[test]
    fn a_chain_of_swaps_ends_and_no_unit_swaps_more_than_it_may() {
        // A lattice 5 across: the unit for the centre has to get past two
        // rows, and the hole is passed out to it through the second.
        for (cap, filled) in [(8, true), (1, false)] {
            let settings = CrowdSettings {
                home_swaps: cap,
                ..CrowdSettings::default()
            };
            let mut scene = Scene::new(2, settings, true);
            scene.push_out(0, 2);
            let (changes, last) = watch(&mut scene, 1500, cap);
            let _ = &changes;
            // It ended: the last change came well before the end of the run,
            // and then nothing moved.
            assert!(last < 1000, "cap {cap}: the last change was in tick {last}");
            let places = scene.places();
            scene.run(100);
            assert!(
                places
                    .iter()
                    .zip(scene.places())
                    .all(|(&before, after)| dist(before, after) <= 5),
                "cap {cap}: still moving at the end"
            );
            if filled {
                assert_eq!(scene.on_spots(), [1; 25]);
                assert!(homes_are_the_spots(&scene));
            } else {
                // With one swap the hole is passed once, and the unit it
                // reaches gives up: the centre stays empty, and no other
                // spot is.
                let on = scene.on_spots();
                assert_eq!(on[0], 0, "{on:?}");
                assert!(on[1..].iter().all(|&count| count == 1), "{on:?}");
            }
        }
    }

    #[test]
    fn nothing_swaps_while_the_group_is_still_walking() {
        // A tenth member has 38 m to go, so the group is not done for 200
        // ticks, and while it is the unit walled out keeps its home (it
        // would have given up in 60 ticks, and swapped in 20), and tries
        // again; the group gets there, and then the swap is made.
        let settings = CrowdSettings {
            home_patience: 60,
            ..CrowdSettings::default()
        };
        let mut scene = Scene::new(1, settings, false);
        let far = scene.crowd.add(
            AgentSpec {
                layer: 0,
                limits: crate::Kinematics::per_second(500, 5_000, 5_000, 10_000, 6_000, 20),
                weight: 1,
            },
            scene.mesh.nearest(p(39_000, 3000), 0).unwrap(),
            Angle::ZERO,
        );
        let mut members = scene.units.clone();
        members.push(far);
        let mut places: Vec<Location> = scene
            .spots
            .iter()
            .map(|&spot| scene.mesh.nearest(spot, 0).unwrap())
            .collect();
        places.push(scene.mesh.nearest(p(1000, 3000), 0).unwrap());
        let route = scene.mesh.find_path_toward(CENTRE, CENTRE, 500).unwrap();
        let group = scene
            .crowd
            .move_group(&[&scene.mesh], &members, route, &places)
            .unwrap();
        scene.run(5);
        scene.push_out(0, 1);
        let homes = scene.homes();
        let (changes, _) = watch(&mut scene, 120, 8);
        assert!(scene.crowd.members(group).is_some(), "the group was done");
        assert_eq!(changes, [0; 9]);
        assert_eq!(scene.homes(), homes);
        // The member out of its spot has not taken the place it is in either.
        assert_eq!(scene.crowd.home(scene.units[0]), Some(CENTRE));
        scene.run(400);
        assert!(scene.crowd.members(group).is_none());
        assert_eq!(scene.on_spots(), [1; 9]);
        assert!(homes_are_the_spots(&scene));
    }

    #[test]
    fn swapping_homes_is_the_same_in_every_run() {
        let mut one = Scene::new(2, CrowdSettings::default(), true);
        let mut other = Scene::new(2, CrowdSettings::default(), true);
        one.push_out(0, 2);
        other.push_out(0, 2);
        for _ in 0..800 {
            one.run(1);
            other.run(1);
            assert_eq!(one.homes(), other.homes());
            assert_eq!(one.places(), other.places());
        }
        assert_eq!(one.events, other.events);
    }

    /// Pushes unit 0 out of the lattice of 3 across and runs `scene` until its
    /// home changes (at most 300 ticks). Says the tick, the place that unit 0
    /// had at the start of that tick, and the other units whose homes changed
    /// in it.
    fn first_swap(scene: &mut Scene) -> (u32, Point, Vec<usize>) {
        scene.push_out(0, 1);
        for tick in 0..300 {
            let before = scene.homes();
            let place = scene.crowd.agents[0].mover.at.point;
            scene.run(1);
            let after = scene.homes();
            if after[0] != before[0] {
                let others = (1..before.len())
                    .filter(|&k| after[k] != before[k])
                    .collect();
                return (tick, place, others);
            }
        }
        panic!("the home of unit 0 did not change in 300 ticks");
    }

    #[test]
    fn a_unit_walled_out_swaps_homes_with_the_nearest_mate_of_its_own_layer() {
        // The lattice is 3 across and the units are numbered from the centre:
        // 0 for the centre, 1, 2 and 3 along the bottom, 4 and 5 at the sides,
        // 6, 7 and 8 along the top, 1100 mm apart. Unit 0 is put 3300 mm below
        // the centre with the centre for its home. It sets off for it, meets
        // unit 2 head on, keeps to the right, and at tick 72, 20 ticks after it
        // last got nearer, stands at (22234, 8763), outside the lattice's
        // lower right corner, beside unit 3, with no way in. It asks for a swap
        // there.
        //
        // Worked out by hand from there. Its own home, the centre, is 2554 mm
        // away. The homes it is nearer to than that are unit 3's, 1142 mm away,
        // unit 5's, 1678 mm, and unit 2's, 2238 mm; every other home is further
        // (unit 8's, the nearest of them, 2598 mm). Each of the three passes
        // the second test, that the two are nearer home together after the
        // swap (the squares of the distances, in square metres, 3.72, 4.03 and
        // 6.22 against 6.52). So the order of the mates is 3, 5, 2.
        //
        // The same scene four times, with different units on layer 1 and the
        // rest on layer 0 (the one mesh serves both, so only the layer
        // differs): with none, and with unit 2, the last of the three, it swaps
        // with unit 3; with unit 3 on layer 1 it takes the next mate of its
        // own layer, unit 5; with units 3 and 5 it takes unit 2.
        for (other, partner) in [(&[][..], 3), (&[2][..], 3), (&[3][..], 5), (&[3, 5][..], 2)] {
            let mut scene = Scene::with_layers(1, CrowdSettings::default(), true, |k| {
                u16::from(other.contains(&k))
            });
            let (tick, place, others) = first_swap(&mut scene);
            assert_eq!(tick, 72, "layer 1: {other:?}");
            assert!(dist(place, p(22_234, 8763)) <= 2, "{place:?}");
            assert_eq!(others, [partner], "layer 1: {other:?}");
            // Unit 0 has its partner's spot for its home, and the partner has
            // the centre.
            let (own, theirs) = (scene.units[0], scene.units[partner]);
            assert_eq!(scene.crowd.home(own), Some(scene.spots[partner]));
            assert_eq!(scene.crowd.home(theirs), Some(CENTRE));

            // The rest of the run: every swap is between units of one layer
            // (`watch` checks it), and every spot is filled in the end, with
            // each unit of layer 1 still on the home it had.
            watch(&mut scene, 600, 8);
            assert_eq!(scene.on_spots(), [1; 9], "layer 1: {other:?}");
            assert!(homes_are_the_spots(&scene));
            for &k in other {
                assert_eq!(scene.crowd.home(scene.units[k]), Some(scene.spots[k]));
            }
        }
    }

    #[test]
    fn a_unit_with_no_mate_on_its_layer_gives_up_as_a_unit_with_no_mate_does() {
        // Unit 0 is on layer 0 and the eight others, which are its band, are on
        // layer 1: no mate is a mate for it, so it cannot swap, and when it
        // gets no nearer home for 200 ticks it gives up and takes the place it
        // is at, as a unit that is allowed no swaps does (see
        // `with_no_swaps_the_unit_walled_out_gives_up_and_its_spot_stays_empty`):
        // it is the only home that changes, once, and the centre stays empty.
        let mut scene = Scene::with_layers(1, CrowdSettings::default(), true, |k| u16::from(k > 0));
        scene.push_out(0, 1);
        let homes = scene.homes();
        let (changes, last) = watch(&mut scene, 800, 8);
        assert_eq!(changes, [1, 0, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(scene.homes()[1..], homes[1..]);
        assert!(scene.crowd.agents.iter().all(|agent| agent.swaps == 0));
        let (home, at) = (scene.crowd.home(scene.units[0]).unwrap(), scene.places()[0]);
        assert!(dist(home, at) <= 300, "{home:?} {at:?}");
        assert!(scene.spots.iter().all(|&spot| dist(home, spot) > 800));
        assert_eq!(scene.on_spots(), [0, 1, 1, 1, 1, 1, 1, 1, 1]);
        // And it did it just when a unit with swaps turned off does, in the
        // same tick and on the same place.
        let off = CrowdSettings {
            home_swaps: 0,
            ..CrowdSettings::default()
        };
        let mut none = Scene::new(1, off, true);
        none.push_out(0, 1);
        let (_, none_last) = watch(&mut none, 800, 0);
        assert_eq!(last, none_last);
        assert_eq!(
            scene.crowd.home(scene.units[0]),
            none.crowd.home(none.units[0])
        );
    }
}
