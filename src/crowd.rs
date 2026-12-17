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
//! visited in id order only because events come out that way.
//!
//! 1. **Snapshot.** Each unit's exact position, velocity, radius and weight,
//!    and whether it is *on its way*: it has a route and the route is
//!    [`Moving`](Status::Moving).
//! 2. **Neighbours.** The units are put in a grid of cells as wide as the
//!    reach by counting sort. Each unit on its way looks in the nine cells
//!    round it for units within `reach` of it, sorted by distance and then id,
//!    and keeps the nearest `max_neighbours`. A unit that is not on its way
//!    looks too if one that is came within reach of it, and otherwise stands
//!    still.
//! 3. **Walls.** A unit's walls are fetched again if it has moved more than a
//!    quarter of `wall_reach` since it last fetched them (a little more for
//!    some units, by id, so that units that set out together do not all
//!    fetch on one tick), every `wall_refresh`
//!    ticks (offset by its id, so that units do not all do it on the same
//!    tick), after [`obstacles_changed`](Crowd::obstacles_changed) and after
//!    [`place`](Crowd::place).
//! 4. **Choose.** A unit on a [`Moving`](Status::Moving) route asks its route
//!    what it wants and how far it has to go, and then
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
//!
//! # What stays the game's
//!
//! - **Planning.** A crowd never plans a route. On [`Event::NeedsRoute`] and
//!   [`Event::Stalled`] the game plans again and calls
//!   [`set_route`](Crowd::set_route); on [`Event::Arrived`] there is nothing
//!   to do.
//! - **Crushing and passing through.** Units never pass through each other
//!   here. A game where a tank crushes infantry, or friends pass through
//!   each other, moves those units itself, or leaves them out of the crowd.
//! - **Aircraft and heights.** A unit walks on one mesh, on one surface.
//! - **Holding a place.** A unit at rest gives way, as a unit that is on its
//!   way does, and stays where it gave way to: it does not go back. A game
//!   that wants a unit to hold its place gives it a weight a good deal more
//!   than the others (a hundred times is enough to take none of the
//!   avoidance), and one that wants it back at its place sends it there.
//! - **Moving a unit out of a doorway.** The crowd moves a unit at rest only
//!   to give way and by separation. Clearing a doorway is the game's choice.
//!
//! Avoidance is sampled, so units can still touch in crowds; separation
//! resolves that. Two units head on in a gap one unit wide cannot both pass,
//! and report [`Event::Stalled`].

use crate::angle::Angle;
use crate::avoid::{self, AvoidSettings, Neighbour, Wish};
use crate::follow::{Follow, FollowSettings, Status};
use crate::geom::{Coord, Point, dist_sq};
use crate::mesh::{Location, NavMesh};
use crate::motion::{Kinematics, Mover, Velocity};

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
}

/// The walls a unit's list has room for to begin with.
const WALLS_ROOM: usize = 64;

impl Default for CrowdSettings {
    /// Neighbours within 8 m, the nearest 6 of them; walls within 6 m
    /// fetched every 16 ticks, the nearest 8 of them (Detour's counts); half
    /// of an overlap removed each tick. A unit is stalled after 100 ticks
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
    Arrived(AgentId),
    /// A unit has made no progress along its route for too long: a wall, a
    /// crowd or too little speed. Plan again.
    Stalled(AgentId),
    /// A unit has left its route. Plan again.
    NeedsRoute(AgentId),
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
}

impl Agent {
    /// Whether it is on a route that is still [`Moving`](Status::Moving).
    fn on_its_way(&self) -> bool {
        self.follow
            .as_ref()
            .is_some_and(|follow| follow.status() == Status::Moving)
    }
}

/// What the other units see of one, at the start of a tick.
#[derive(Clone, Copy, Debug)]
struct Body {
    at: (i64, i64),
    velocity: Velocity,
    radius: Coord,
    weight: u16,
    /// It is on its way: units at rest near it have to see where it is going.
    active: bool,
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
    next_id: u32,
    ticks: u64,
    scratch: Scratch,
}

impl Crowd {
    /// An empty crowd.
    pub fn new(settings: CrowdSettings) -> Self {
        Self {
            settings,
            agents: Vec::new(),
            next_id: 0,
            ticks: 0,
            scratch: Scratch::default(),
        }
    }

    /// Adds a unit standing at `at`, facing `heading`, with no route. Ids go
    /// 0, 1, 2 and so on and are never reused.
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
                self.agents.remove(slot);
                true
            }
            None => false,
        }
    }

    /// Gives a unit a route, in place of any it had. Its sight checks are
    /// staggered by its id, as [`Follow::with_stagger`] does. Returns whether
    /// the unit is in the crowd.
    pub fn set_route(&mut self, id: AgentId, route: Follow) -> bool {
        let Some(slot) = self.slot(id) else {
            return false;
        };
        self.agents[slot].follow = Some(route.with_stagger(id.0));
        true
    }

    /// Drops a unit's route. It brakes to a halt, and from then on is at
    /// rest: it gives way to others that come near it, in proportion to its
    /// weight. Returns whether the unit is in the crowd.
    pub fn stop(&mut self, id: AgentId) -> bool {
        let Some(slot) = self.slot(id) else {
            return false;
        };
        self.agents[slot].follow = None;
        true
    }

    /// Puts a unit somewhere else: the game moved it by its own rules. See
    /// [`Mover::place`]. The route is kept, and reports
    /// [`NeedsRoute`](Event::NeedsRoute) if the unit is no longer on it.
    /// Returns whether the unit is in the crowd.
    pub fn place(&mut self, id: AgentId, at: Location) -> bool {
        let Some(slot) = self.slot(id) else {
            return false;
        };
        let agent = &mut self.agents[slot];
        agent.mover.place(at);
        agent.walls_valid = false;
        true
    }

    /// Says that obstacles were laid or lifted on any mesh: every unit
    /// fetches its walls again on the next tick.
    pub fn obstacles_changed(&mut self) {
        for agent in &mut self.agents {
            agent.walls_valid = false;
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
            ticks,
            scratch,
            ..
        } = self;

        snapshot(agents, scratch);
        choose_velocities(settings, agents, scratch, meshes, *ticks);

        // Step.
        for (agent, &want) in agents.iter_mut().zip(&scratch.chosen) {
            let mesh = meshes[usize::from(agent.spec.layer)];
            agent.mover.step(mesh, &agent.spec.limits, want);
        }

        separate(settings, agents, scratch, meshes);
        update_routes(settings, agents, meshes, *ticks, events);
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
        }
    }
}

/// Step 1: what each unit looks like to the others.
fn snapshot(agents: &[Agent], scratch: &mut Scratch) {
    scratch.bodies.clear();
    scratch.bodies.extend(agents.iter().map(|agent| Body {
        at: agent.mover.exact(),
        velocity: agent.mover.velocity,
        radius: agent.spec.limits.radius,
        weight: agent.spec.weight,
        active: agent.on_its_way(),
    }));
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
        points,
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
    points.clear();
    points.extend(bodies.iter().map(|body| body.at));
    grid.build(points, reach);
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

    // How long it has been held up: the ticks it was on its way and went
    // slower than an eighth of its top speed, less those it did not.
    let on_its_way = agent.on_its_way();
    if on_its_way {
        let top = u64::from(agent.spec.limits.top_speed);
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
    if active {
        for &(_, j) in near.iter() {
            if !bodies[j as usize].active {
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
            standing: false,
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

    let wish = match &agent.follow {
        Some(follow) if on_its_way => Wish {
            velocity: follow.want(&agent.mover, &agent.spec.limits),
            left: u32::try_from(follow.left(&agent.mover)).unwrap_or(u32::MAX),
            waited: agent.waited,
        },
        _ => Wish {
            waited: agent.waited,
            ..Wish::of(Velocity::ZERO)
        },
    };
    avoid::choose(
        &agent.mover,
        &agent.spec.limits,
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
            // two share by weight; the other unit takes the rest.
            let k = avoid::share(agents[i].spec.weight, agents[j].spec.weight) as u128;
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
            Some(Status::Arrived) => events.push(Event::Arrived(agent.id)),
            Some(Status::Stalled) => events.push(Event::Stalled(agent.id)),
            Some(Status::NeedsRoute) => events.push(Event::NeedsRoute(agent.id)),
            Some(Status::Moving) | None => {}
        }
    }
}
