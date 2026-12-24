//! Orders on open ground: one big group, or two that cross, and many units sent
//! one by one to one point. The groups of 25, 60 and 100 that go alone, the two
//! of 60 that cross and the units sent one by one run with each of three
//! settings: the default ones, two of the switches that are off by default
//! turned on (`spot_swap_after` 20 and `wait_ticks` 300), and
//! [`CrowdSettings::for_groups`], which turns on all that helps a big order:
//! those two, arriving beside (early too), the crowd's own retries and closing
//! up. The four orders of record, of 200 and 400 units a group, run with
//! `for_groups` only, and so do two groups that go alone from shifted starts.
//! The tests of trying again and of closing up hold one rule each, on top of the
//! three settings that `for_groups` had in 0.11.0, spelled out.
//!
//! The units are those of [`typical_limits`], 1 m across and of weight 1, on
//! one polygon of ground with nothing on it (270 m by 120 m for the groups,
//! 200 m square for the units sent to one point), and they start in a block
//! with 1.2 m between centres.
//!
//! A group starts with its middle at (0, 0), heading east, and is sent 150 m
//! east as a game sends one: a route from its first member, spots 1.2 m apart
//! round the goal ([`NavMesh::spots_round`]), shared out by [`assign`], and
//! [`Crowd::move_group`]. A second group starts with its middle at (150 m, 0),
//! heading west, and is sent to (0, 0), so that the two cross: each is sent to
//! where the other started. In one order of record the second group starts
//! instead with its middle at (75 m, -75 m), heading north, and is sent to (75 m,
//! 75 m), so that the two cross at right angles. The groups that run with each of
//! the three settings run with no new route, where the events are only counted,
//! and with new routes, where a member that reports `Stalled` or `NeedsRoute` is
//! given a route from its own place to its spot ([`Crowd::set_member_route`]),
//! up to 5 times. A scene can also move every start place by up to 300 mm, a
//! shifted start; only the test of shifted starts does that.
//!
//! The units sent to one point are in no group. Their block has its middle 40 m
//! west of (0, 0), and each is sent to (0, 0) by itself. They are sent once, or
//! sent again: a unit that reports `Stalled` or `NeedsRoute` is sent there
//! again the same way, up to 5 times.
//!
//! A scene that runs both ways, with new routes and without, is one run up to
//! the first tick in which a unit reports. So that much is run once: the crowd
//! is cloned there, and each copy takes the events of that tick in its own way
//! and carries on. With `for_groups` no unit of the orders sent one by one
//! reports, so that there is one run.
//!
//! A run ends when no unit has changed place for 300 ticks, or for 500 with the
//! units sent one by one, and every run must end so, not at 12,000 ticks.
//!
//! The counts are asserted as they are, not as they should be: they say what
//! the library does today, and a change that moves one says which and why.
//!
//! In every run no unit says `Arrived` from further from its home than the
//! greater of `beside_reach` and `follow.arrive_reach`.

use super::support::*;

/// The most ticks of a run. No run may get this far.
const MOST: u64 = 12_000;

/// Between the centres of units that stand in a block, and of the spots.
const APART: Coord = 1_200;

/// How far a group goes.
const FAR: Coord = 150_000;

/// The most new routes that one unit is given.
const AGAIN: u32 = 5;

/// The settings that a scene is run with.
#[derive(Clone, Copy, Debug)]
enum Settings {
    /// `CrowdSettings::default()`.
    Default,
    /// The default with the two switches turned on.
    Switches,
    /// `Switches` with `beside_reach` 8 m: the three settings that
    /// `CrowdSettings::for_groups(500)` turned on in 0.11.0, spelled out, for
    /// the tests that hold one rule on top of them.
    Three,
    /// `CrowdSettings::for_groups(500)`, for units 1 m across.
    Groups,
    /// `Three` with `retries` at [`AGAIN`].
    TryingAgain,
    /// `Three` with `retries` at 8, and closing up every 100 ticks, 24 times.
    ClosingUp,
}

/// The settings, in the order in which every test gives its counts.
const SETTINGS: [Settings; 3] = [Settings::Default, Settings::Switches, Settings::Groups];

impl Settings {
    fn values(self) -> CrowdSettings {
        let default = CrowdSettings::default();
        match self {
            Settings::Default => default,
            Settings::Switches => CrowdSettings {
                spot_swap_after: 20,
                wait_ticks: 300,
                ..default
            },
            Settings::Three => CrowdSettings {
                beside_reach: 8_000,
                ..Settings::Switches.values()
            },
            Settings::Groups => CrowdSettings::for_groups(500),
            Settings::TryingAgain => CrowdSettings {
                retries: AGAIN,
                ..Settings::Three.values()
            },
            Settings::ClosingUp => CrowdSettings {
                retries: 8,
                close_up_every: 100,
                close_up_times: 24,
                ..Settings::Three.values()
            },
        }
    }

    /// The furthest from its home that a unit may be when it says `Arrived`.
    fn arrives_within(self) -> Coord {
        let values = self.values();
        values.beside_reach.max(values.follow.arrive_reach)
    }
}

/// What a run counted.
#[derive(Debug, PartialEq, Eq)]
struct Counts {
    /// Units whose status is `Arrived` at the end.
    arrived: usize,
    /// Units whose status is `Stalled` at the end.
    stalled: usize,
    /// Units whose route is still `Moving` at the end.
    moving: usize,
    /// Groups for which `Event::GroupArrived` was reported.
    groups_done: usize,
    /// New routes given to units that reported.
    new_routes: usize,
}

/// [`Counts`], in the order of its fields.
const fn counted(
    arrived: usize,
    stalled: usize,
    moving: usize,
    groups_done: usize,
    new_routes: usize,
) -> Counts {
    Counts {
        arrived,
        stalled,
        moving,
        groups_done,
        new_routes,
    }
}

/// Adds `count` units in a block whose middle is at `middle`, all on the
/// ground of `mesh` and heading `heading`, each moved from its place in the
/// block by what `offset` gives for it.
fn block(
    crowd: &mut Crowd,
    mesh: &NavMesh,
    count: usize,
    middle: Point,
    heading: Angle,
    offset: &mut dyn FnMut() -> (Coord, Coord),
) -> Vec<AgentId> {
    let columns = (1..).find(|c| c * c >= count).unwrap();
    let rows = count.div_ceil(columns);
    // The place of column or row `k` of `of`, from the middle.
    let along = |k: usize, of: usize| (2 * k as Coord - (of as Coord - 1)) * APART / 2;
    (0..count)
        .map(|k| {
            let (dx, dy) = offset();
            let x = middle.x + along(k % columns, columns) + dx;
            let y = middle.y + along(k / columns, rows) + dy;
            let spec = AgentSpec {
                layer: 0,
                limits: typical_limits(),
                weight: 1,
            };
            crowd.add(spec, standing(mesh, p(x, y)), heading)
        })
        .collect()
}

/// What the runs of a scene go by, beside the crowd that they run.
struct Scene {
    mesh: NavMesh,
    /// A run is at rest when no unit has changed place for this many ticks.
    quiet: u32,
    /// The furthest from its home that a unit may be when it says `Arrived`.
    within: Coord,
    /// Gives a unit that has reported a new route, and says whether it did.
    again: fn(&NavMesh, &mut Crowd, AgentId) -> bool,
}

/// A run as far as it has got. A clone carries on as the run itself would.
#[derive(Clone)]
struct Run {
    crowd: Crowd,
    /// Where each unit was after the last tick.
    was: Vec<Point>,
    /// The spot that each unit of a group had after the last tick.
    spots: Vec<Option<Location>>,
    /// For how many of the last ticks no unit has changed place.
    still: u32,
    /// The new routes given to each unit.
    given: Vec<u32>,
    /// Groups for which `Event::GroupArrived` was reported.
    groups_done: usize,
}

/// Where each unit of `crowd` is.
fn places(crowd: &Crowd) -> Vec<Point> {
    crowd.agents().map(|(_, unit)| unit.at.point).collect()
}

/// The spot of each unit of `crowd` that has one.
fn spots(crowd: &Crowd) -> Vec<Option<Location>> {
    crowd.agents().map(|(id, _)| crowd.spot(id)).collect()
}

impl Run {
    /// The run of `crowd`, with its orders given, before its first tick.
    fn new(crowd: Crowd) -> Self {
        Self {
            was: places(&crowd),
            spots: spots(&crowd),
            still: 0,
            given: vec![0; crowd.len()],
            groups_done: 0,
            crowd,
        }
    }

    /// What the units are doing now, with what the run has counted.
    fn counts(&self) -> Counts {
        let of = |status| {
            self.crowd
                .agents()
                .filter(|(_, unit)| unit.status == Some(status))
                .count()
        };
        let counts = counted(
            of(Status::Arrived),
            of(Status::Stalled),
            of(Status::Moving),
            self.groups_done,
            self.given.iter().sum::<u32>() as usize,
        );
        // No unit is left in want of a route.
        assert_eq!(
            counts.arrived + counts.stalled + counts.moving,
            self.crowd.len(),
            "{counts:?}"
        );
        counts
    }
}

impl Scene {
    /// Runs one tick, and puts its events in `events`. Fails if the run has had
    /// [`MOST`] ticks and is not at rest, or if a unit says `Arrived` from too
    /// far off.
    fn tick(&self, run: &mut Run, events: &mut Vec<Event>) {
        assert!(
            run.crowd.tick_count() < MOST,
            "not at rest after {MOST} ticks: nothing has moved for {} of them",
            run.still
        );
        run.crowd.tick(&[&self.mesh], events);
        for &event in events.iter() {
            if let Event::Arrived(id) = event {
                self.check_arrival(run, id);
            }
        }
        let now = places(&run.crowd);
        run.still = if now == run.was { run.still + 1 } else { 0 };
        run.was = now;
        run.spots = spots(&run.crowd);
    }

    /// Fails if the unit that has said `Arrived` in the last tick is further
    /// from its home than it may be. A member that arrives may, later in the
    /// same tick, be taken by a mate to swap spots with, and its home is then
    /// the mate's old spot: for such a member the check is against the spot it
    /// arrived at.
    fn check_arrival(&self, run: &Run, id: AgentId) {
        let at = run.crowd.agent(id).unwrap().at.point;
        let home = run.crowd.home(id).unwrap();
        let place = match run.spots[id.index() as usize] {
            Some(spot) if spot.point != home => spot.point,
            _ => home,
        };
        let apart = dist(at, place);
        assert!(
            apart <= i64::from(self.within),
            "{id:?} arrived {apart} mm off at tick {}",
            run.crowd.tick_count()
        );
    }

    /// Takes the events of the last tick: counts the groups that are done and,
    /// with `new_routes`, gives each unit that reports a new route, up to
    /// [`AGAIN`] times.
    fn take(&self, run: &mut Run, events: &[Event], new_routes: bool) {
        for &event in events {
            match event {
                Event::GroupArrived(_) => run.groups_done += 1,
                Event::Stalled(id) | Event::NeedsRoute(id) if new_routes => {
                    let k = id.index() as usize;
                    if run.given[k] < AGAIN && (self.again)(&self.mesh, &mut run.crowd, id) {
                        run.given[k] += 1;
                    }
                }
                _ => {}
            }
        }
    }

    /// Carries `run` on until it is at rest, and counts. `events` are those of
    /// its last tick, not yet taken: none if it has had no tick.
    fn finish(&self, mut run: Run, mut events: Vec<Event>, new_routes: bool) -> Counts {
        loop {
            self.take(&mut run, &events, new_routes);
            if run.still == self.quiet {
                return run.counts();
            }
            self.tick(&mut run, &mut events);
        }
    }

    /// Both runs of the scene from `run`, which has had no tick: the one with no
    /// new route, then the one with new routes. What they share is run once.
    fn both(&self, mut run: Run) -> [Counts; 2] {
        let mut events = Vec::new();
        // As one run, up to the first report, or to rest with none.
        loop {
            self.tick(&mut run, &mut events);
            let reported = events
                .iter()
                .any(|event| matches!(event, Event::Stalled(_) | Event::NeedsRoute(_)));
            if reported || run.still == self.quiet {
                break;
            }
            self.take(&mut run, &events, false);
        }
        [
            self.finish(run.clone(), events.clone(), false),
            self.finish(run, events, true),
        ]
    }
}

/// Gives a member of a group a route from its own place to its spot.
fn to_its_spot(mesh: &NavMesh, crowd: &mut Crowd, id: AgentId) -> bool {
    let here = crowd.agent(id).unwrap().at;
    let Some(spot) = crowd.spot(id) else {
        return false;
    };
    mesh.find_path_between(here, spot)
        .is_some_and(|route| crowd.set_member_route(id, route))
}

/// Sends a unit in no group to (0, 0) from where it is.
fn to_the_point(mesh: &NavMesh, crowd: &mut Crowd, id: AgentId) -> bool {
    let here = crowd.agent(id).unwrap().at.point;
    let route = mesh.find_path_toward(here, p(0, 0), 500).unwrap();
    crowd.set_route(id, Follow::new(route))
}

/// Where a group starts (the middle of its block), how it faces and where it
/// is sent.
type Way = (Point, Angle, Point);

/// The scene of one group, or of two that cross head on, with `sizes` units in
/// each, and the run of it with the orders given. A `shift` above 0 is a shifted
/// start, drawn from it.
fn group_scene(sizes: &[usize], shift: u64, settings: Settings) -> (Scene, Run) {
    let corners = [
        p(-60_000, -60_000),
        p(FAR + 60_000, -60_000),
        p(FAR + 60_000, 60_000),
        p(-60_000, 60_000),
    ];
    let ways = [
        (p(0, 0), Angle::ZERO, p(FAR, 0)),
        (p(FAR, 0), Angle::HALF, p(0, 0)),
    ];
    scene_of(corners, ways, sizes, shift, settings)
}

/// The scene of two groups of `size` units that cross at right angles in the
/// middle of both their ways, on ground that holds both, and the run of it with
/// the orders given.
fn right_angle_scene(size: usize, settings: Settings) -> (Scene, Run) {
    let corners = [
        p(-80_000, -130_000),
        p(FAR + 80_000, -130_000),
        p(FAR + 80_000, 130_000),
        p(-80_000, 130_000),
    ];
    let ways = [
        (p(0, 0), Angle::ZERO, p(FAR, 0)),
        (p(FAR / 2, -FAR / 2), Angle::QUARTER, p(FAR / 2, FAR / 2)),
    ];
    scene_of(corners, ways, &[size, size], 0, settings)
}

/// The scene of the groups of `sizes` units, each sent its own of the two
/// `ways`, on one rectangle of ground with these `corners`.
fn scene_of(
    corners: [Point; 4],
    ways: [Way; 2],
    sizes: &[usize],
    shift: u64,
    settings: Settings,
) -> (Scene, Run) {
    let mesh = NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]]).unwrap();
    let mut crowd = Crowd::new(settings.values());

    let mut drawn = Rng(shift.wrapping_mul(0x9E37_79B9_7F4A_7C15));
    let mut offset = || {
        if shift == 0 {
            return (0, 0);
        }
        // A point of a disc of 300 mm.
        loop {
            let dx = drawn.below(601) as Coord - 300;
            let dy = drawn.below(601) as Coord - 300;
            if dx * dx + dy * dy <= 300 * 300 {
                return (dx, dy);
            }
        }
    };
    let groups: Vec<(Vec<AgentId>, Point)> = sizes
        .iter()
        .zip(ways)
        .map(|(&size, (middle, heading, goal))| {
            let units = block(&mut crowd, &mesh, size, middle, heading, &mut offset);
            (units, goal)
        })
        .collect();
    for (units, goal) in &groups {
        let first = crowd.agent(units[0]).unwrap().at;
        let route = mesh.find_path_toward(first.point, *goal, 500).unwrap();
        let spots = mesh.spots_round(first, *goal, units.len(), APART);
        assert_eq!(spots.len(), units.len(), "a spot for each");
        let here: Vec<Point> = units
            .iter()
            .map(|&id| crowd.agent(id).unwrap().at.point)
            .collect();
        let there: Vec<Point> = spots.iter().map(|spot| spot.point).collect();
        let mine: Vec<Location> = assign(&here, &there).iter().map(|&k| spots[k]).collect();
        crowd.move_group(&[&mesh], units, route, &mine).unwrap();
    }

    let scene = Scene {
        mesh,
        quiet: 300,
        within: settings.arrives_within(),
        again: to_its_spot,
    };
    (scene, Run::new(crowd))
}

/// The scene of `units` units sent one by one to one point, and the run of it
/// with each sent.
fn point_scene(units: usize, settings: Settings) -> (Scene, Run) {
    let mesh = NavMesh::from_polygons(&rect(-100, -100, 100, 100), &[[0, 1, 2, 3]]).unwrap();
    let mut crowd = Crowd::new(settings.values());
    let ids = block(
        &mut crowd,
        &mesh,
        units,
        p(-40_000, 0),
        Angle::ZERO,
        &mut || (0, 0),
    );
    for id in ids {
        assert!(to_the_point(&mesh, &mut crowd, id));
    }
    let scene = Scene {
        mesh,
        quiet: 500,
        within: settings.arrives_within(),
        again: to_the_point,
    };
    (scene, Run::new(crowd))
}

/// Asserts, with `settings`, what the two runs of one group, or of two that
/// cross, count: with no new route, and with new routes.
fn groups_both_with(sizes: &[usize], settings: Settings, expected: [Counts; 2]) {
    let (scene, run) = group_scene(sizes, 0, settings);
    assert_eq!(scene.both(run), expected, "{sizes:?}, {settings:?}");
}

/// [`groups_both_with`] each of [`SETTINGS`] in turn.
fn groups_both(sizes: &[usize], expected: [[Counts; 2]; SETTINGS.len()]) {
    for (settings, expected) in SETTINGS.into_iter().zip(expected) {
        groups_both_with(sizes, settings, expected);
    }
}

/// Asserts what `units` units sent to one point count. With the default
/// settings and with the two switches, what the two runs count: sent once, and
/// sent again. With `for_groups` no unit reports, so that there is one run:
/// every unit arrives, with no new route, and the last says so in tick `last`.
fn point_both(units: usize, expected: [[Counts; 2]; 2], last: u64) {
    let both = [Settings::Default, Settings::Switches];
    for (settings, expected) in both.into_iter().zip(expected) {
        let (scene, run) = point_scene(units, settings);
        assert_eq!(scene.both(run), expected, "{units} units, {settings:?}");
    }

    let (scene, mut run) = point_scene(units, Settings::Groups);
    let mut events = Vec::new();
    let mut arrived = 0;
    while run.still < scene.quiet {
        scene.tick(&mut run, &mut events);
        for event in &events {
            match event {
                Event::Arrived(_) => arrived = run.crowd.tick_count(),
                Event::Stalled(_) | Event::NeedsRoute(_) => {
                    panic!(
                        "{units} units: {event:?} at tick {}",
                        run.crowd.tick_count()
                    );
                }
                _ => {}
            }
        }
    }
    assert_eq!(run.counts(), counted(units, 0, 0, 0, 0), "{units} units");
    assert_eq!(arrived, last, "{units} units");
}

// -------------------------------------------------------------- groups
//
// Each line of a test is one of the settings, the default first, then the
// switches, then `for_groups`: the run with no new route, then the run with new
// routes. A run's counts are units arrived, stalled and still moving, groups
// done, and new routes given.

#[test]
fn a_group_of_25_without_and_with_new_routes() {
    groups_both(
        &[25],
        [
            [counted(21, 4, 0, 0, 0), counted(24, 1, 0, 0, 10)],
            [counted(24, 1, 0, 0, 0), counted(25, 0, 0, 1, 1)],
            [counted(25, 0, 0, 1, 0), counted(25, 0, 0, 1, 0)],
        ],
    );
}

#[test]
fn a_group_of_60_without_and_with_new_routes() {
    groups_both(
        &[60],
        [
            [counted(55, 5, 0, 0, 0), counted(59, 1, 0, 0, 8)],
            [counted(59, 1, 0, 0, 0), counted(60, 0, 0, 1, 1)],
            [counted(60, 0, 0, 1, 0), counted(60, 0, 0, 1, 0)],
        ],
    );
}

#[test]
fn a_group_of_100_without_and_with_new_routes() {
    groups_both(
        &[100],
        [
            [counted(88, 12, 0, 0, 0), counted(96, 4, 0, 0, 35)],
            [counted(98, 2, 0, 0, 0), counted(100, 0, 0, 1, 2)],
            [counted(100, 0, 0, 1, 0), counted(100, 0, 0, 1, 0)],
        ],
    );
}

#[test]
fn two_groups_of_60_that_cross_without_and_with_new_routes() {
    groups_both(
        &[60, 60],
        [
            [counted(85, 35, 0, 0, 0), counted(120, 0, 0, 2, 62)],
            [counted(114, 6, 0, 0, 0), counted(120, 0, 0, 2, 10)],
            [counted(120, 0, 0, 2, 0), counted(120, 0, 0, 2, 0)],
        ],
    );
}

// ---------------------------------------------------------- big orders
//
// Four big orders with `for_groups`, as a game gives them, the orders of record:
// no route comes from the game, and the crowd does the rest. Each holds that
// every unit arrives, that every group is done and that no unit reports, with
// the tick of the last `GroupArrived`, how many members stand on a spot of their
// group, one to a spot, when the run is at rest, and the last tick in which a
// unit changes place.

/// What came of an order of record.
#[derive(Debug, PartialEq, Eq)]
struct BigOrder {
    /// Units whose status is `Arrived` at the end.
    arrived: usize,
    /// Groups for which `Event::GroupArrived` was reported.
    groups_done: usize,
    /// The tick of the last `GroupArrived`.
    last_done: u64,
    /// Members on a spot of their group, one to a spot, when at rest.
    filled: usize,
    /// The last tick in which a unit changes place.
    at_rest: u64,
}

/// [`BigOrder`], in the order of its fields.
const fn big(
    arrived: usize,
    groups_done: usize,
    last_done: u64,
    filled: usize,
    at_rest: u64,
) -> BigOrder {
    BigOrder {
        arrived,
        groups_done,
        last_done,
        filled,
        at_rest,
    }
}

/// Carries `run`, of groups of `size` units each, to rest, and counts. Fails at
/// a report.
fn big_order(scene: &Scene, mut run: Run, size: usize) -> BigOrder {
    let (units, spots) = (ids(&run.crowd), run.spots.clone());
    let mut events = Vec::new();
    let mut last_done = 0;
    while run.still < scene.quiet {
        scene.tick(&mut run, &mut events);
        for event in &events {
            match event {
                Event::GroupArrived(_) => last_done = run.crowd.tick_count(),
                Event::Stalled(_) | Event::NeedsRoute(_) => {
                    panic!("{event:?} at tick {}", run.crowd.tick_count());
                }
                _ => {}
            }
        }
        scene.take(&mut run, &events, false);
    }
    // Each group on its own spots.
    let filled = units
        .chunks(size)
        .zip(spots.chunks(size))
        .map(|(units, spots)| on_spots(&run.crowd, units, spots))
        .sum();
    BigOrder {
        arrived: run.counts().arrived,
        groups_done: run.groups_done,
        last_done,
        filled,
        at_rest: run.crowd.tick_count() - u64::from(scene.quiet),
    }
}

#[test]
fn a_group_of_200_is_done_and_fills_its_block() {
    let (scene, run) = group_scene(&[200], 0, Settings::Groups);
    assert_eq!(big_order(&scene, run, 200), big(200, 1, 892, 200, 1_317));
}

#[test]
fn a_group_of_400_is_done_and_fills_its_block() {
    let (scene, run) = group_scene(&[400], 0, Settings::Groups);
    assert_eq!(big_order(&scene, run, 400), big(400, 1, 1_252, 400, 2_909));
}

#[test]
fn two_groups_of_200_that_swap_ground_are_done_and_fill_their_blocks() {
    let (scene, run) = group_scene(&[200, 200], 0, Settings::Groups);
    assert_eq!(big_order(&scene, run, 200), big(400, 2, 1_526, 400, 2_452));
}

#[test]
fn two_groups_of_200_that_cross_at_right_angles_are_done_and_fill_their_blocks() {
    let (scene, run) = right_angle_scene(200, Settings::Groups);
    assert_eq!(big_order(&scene, run, 200), big(400, 2, 1_423, 400, 2_071));
}

// ------------------------------------------------------ shifted starts
//
// The start in a block is kind to a group that goes alone and gets no new route
// (see Big groups on open ground in the README), so these two start from a
// shifted start: of the shifts 1 to 5, the one from which the fewest members got
// in with the three settings that `for_groups` had in 0.11.0, the first of those
// where two are the same: then 60, 59, 58, 57 and 60 of the 60 got in, and 99,
// 99, 100, 99 and 100 of the 100. With `for_groups` every member gets in from
// each of the five. (Measured once.)

#[test]
fn groups_of_60_and_100_from_shifted_starts_get_in_with_no_new_route() {
    // The size, the shift, what the run counts, and the floor: the fewest that
    // may arrive if a change moves the counts.
    for (size, shift, expected, floor) in [
        (60, 4, counted(60, 0, 0, 1, 0), 55),
        (100, 1, counted(100, 0, 0, 1, 0), 95),
    ] {
        let (scene, run) = group_scene(&[size], shift, Settings::Groups);
        let counts = scene.finish(run, Vec::new(), false);
        assert_eq!(counts, expected, "{size} units, shift {shift}");
        assert!(counts.arrived >= floor, "{size} units: {counts:?}");
    }
}

// --------------------------------------------------- units to one point
//
// As for the groups, the run with the units sent once first. The units are in
// no group, so no group is done.

#[test]
fn ten_units_sent_to_one_point_once_and_again() {
    point_both(
        10,
        [
            [counted(8, 2, 0, 0, 0), counted(10, 0, 0, 0, 5)],
            [counted(8, 2, 0, 0, 0), counted(10, 0, 0, 0, 6)],
        ],
        236,
    );
}

#[test]
fn twenty_five_units_sent_to_one_point_once_and_again() {
    point_both(
        25,
        [
            [counted(8, 17, 0, 0, 0), counted(13, 12, 0, 0, 69)],
            [counted(13, 12, 0, 0, 0), counted(21, 4, 0, 0, 43)],
        ],
        335,
    );
}

#[test]
fn sixty_units_sent_to_one_point_once_and_again() {
    point_both(
        60,
        [
            [counted(17, 43, 0, 0, 0), counted(25, 35, 0, 0, 211)],
            [counted(22, 38, 0, 0, 0), counted(46, 14, 0, 0, 129)],
        ],
        629,
    );
}

// ------------------------------------------------------ trying again
//
// The three settings that `for_groups` had in 0.11.0 with `retries` at `AGAIN`:
// the crowd gives a unit that would report a route itself, and none comes from
// the game.

/// Carries `run` on until it is at rest, giving the units that report new routes
/// only with `new_routes`, and gives it at its end, with how many reports there
/// were.
fn to_rest(scene: &Scene, mut run: Run, new_routes: bool) -> (Run, usize) {
    let mut events = Vec::new();
    let mut reports = 0;
    while run.still < scene.quiet {
        scene.tick(&mut run, &mut events);
        reports += events
            .iter()
            .filter(|event| matches!(event, Event::Stalled(_) | Event::NeedsRoute(_)))
            .count();
        scene.take(&mut run, &events, new_routes);
    }
    (run, reports)
}

#[test]
fn two_groups_of_60_that_cross_get_in_with_no_new_route_from_the_game() {
    let (scene, run) = group_scene(&[60, 60], 0, Settings::TryingAgain);
    let (tried, reports) = to_rest(&scene, run, false);
    assert_eq!(reports, 0);
    assert_eq!(tried.counts(), counted(120, 0, 0, 2, 0));
    // The run is the one in which the game gives the routes, with the same
    // settings but no retries: every unit ends where it ends there.
    let (scene, run) = group_scene(&[60, 60], 0, Settings::Three);
    let (given, _) = to_rest(&scene, run, true);
    assert_eq!(given.counts(), counted(120, 0, 0, 2, 5));
    assert_eq!(places(&tried.crowd), places(&given.crowd));
    assert_eq!(tried.crowd.tick_count(), given.crowd.tick_count());
}

#[test]
fn sixty_units_sent_to_one_point_get_there_with_no_new_route_from_the_game() {
    let (scene, run) = point_scene(60, Settings::TryingAgain);
    let (tried, reports) = to_rest(&scene, run, false);
    assert_eq!(reports, 0);
    assert_eq!(tried.counts(), counted(60, 0, 0, 0, 0));
}

// -------------------------------------------------------- closing up
//
// The three settings that `for_groups` had in 0.11.0, with `retries` at 8 and
// closing up every 100 ticks, 24 times. No route comes from the game, and no
// unit reports. A unit stands on a spot when it is within 200 mm of it, and the
// spots are 1.2 m apart, so one spot has one unit.

/// How near a spot a unit stands on it.
const ON: i64 = 200;

/// How many of `units` stand on a spot of `spots` that no other of them stands
/// on.
fn on_spots(crowd: &Crowd, units: &[AgentId], spots: &[Option<Location>]) -> usize {
    let mut taken: Vec<usize> = units
        .iter()
        .filter_map(|&id| {
            let at = crowd.agent(id).unwrap().at.point;
            spots
                .iter()
                .position(|spot| spot.is_some_and(|spot| dist(at, spot.point) <= ON))
        })
        .collect();
    taken.sort_unstable();
    taken.dedup();
    taken.len()
}

/// The units of `crowd`, in id order.
fn ids(crowd: &Crowd) -> Vec<AgentId> {
    crowd.agents().map(|(id, _)| id).collect()
}

/// Carries `run` on to the next tick in which a group is done, with no report.
fn to_done(scene: &Scene, run: &mut Run) {
    let mut events = Vec::new();
    let done = run.groups_done;
    while run.groups_done == done {
        scene.tick(run, &mut events);
        assert!(
            !events
                .iter()
                .any(|event| matches!(event, Event::Stalled(_) | Event::NeedsRoute(_))),
            "{events:?}"
        );
        scene.take(run, &events, false);
    }
}

/// Runs `ticks` ticks of `run`, in which nothing is said.
fn run_on(scene: &Scene, run: &mut Run, ticks: u32) {
    let mut events = Vec::new();
    for _ in 0..ticks {
        scene.tick(run, &mut events);
        assert_eq!(events, []);
    }
}

#[test]
fn closing_up_puts_every_member_of_one_group_on_a_spot() {
    // The size, and how many members stand on a spot in the tick in which the
    // group is done.
    for (size, when_done) in [(25, 9), (60, 27), (100, 59)] {
        let (scene, mut run) = group_scene(&[size], 0, Settings::ClosingUp);
        let (units, spots) = (ids(&run.crowd), run.spots.clone());
        to_done(&scene, &mut run);
        assert_eq!(on_spots(&run.crowd, &units, &spots), when_done, "{size}");
        let (run, reports) = to_rest(&scene, run, false);
        assert_eq!(reports, 0);
        assert_eq!(run.counts(), counted(size, 0, 0, 1, 0));
        assert_eq!(on_spots(&run.crowd, &units, &spots), size, "{size}");
    }
}

#[test]
fn closing_up_puts_every_member_of_two_groups_that_cross_on_a_spot() {
    let (scene, run) = group_scene(&[60, 60], 0, Settings::ClosingUp);
    let (units, spots) = (ids(&run.crowd), run.spots.clone());
    let (run, reports) = to_rest(&scene, run, false);
    assert_eq!(reports, 0);
    assert_eq!(run.counts(), counted(120, 0, 0, 2, 0));
    // Each group on its own spots.
    for (units, spots) in units.chunks(60).zip(spots.chunks(60)) {
        assert_eq!(on_spots(&run.crowd, units, spots), 60);
    }
}

#[test]
fn a_quarter_of_a_group_that_closes_up_is_sent_away_and_the_rest_fill_spots() {
    let (scene, mut run) = group_scene(&[60], 0, Settings::ClosingUp);
    let spots = run.spots.clone();
    to_done(&scene, &mut run);
    run_on(&scene, &mut run, 50);
    // The 15 that stand furthest north go 40 m north as a group of their own.
    let mut units = ids(&run.crowd);
    units.sort_by_key(|&id| (-run.crowd.agent(id).unwrap().at.point.y, id));
    let (away, stay) = units.split_at(15);
    let first = run.crowd.agent(away[0]).unwrap().at;
    let goal = p(first.point.x, first.point.y + 40_000);
    let route = scene.mesh.find_path_toward(first.point, goal, 500).unwrap();
    let there = scene.mesh.spots_round(first, goal, away.len(), APART);
    let here: Vec<Point> = away
        .iter()
        .map(|&id| run.crowd.agent(id).unwrap().at.point)
        .collect();
    let points: Vec<Point> = there.iter().map(|spot| spot.point).collect();
    let mine: Vec<Location> = assign(&here, &points).iter().map(|&k| there[k]).collect();
    run.crowd
        .move_group(&[&scene.mesh], away, route, &mine)
        .unwrap();
    run.spots = self::spots(&run.crowd);
    run.still = 0;

    let (run, reports) = to_rest(&scene, run, false);
    assert_eq!(reports, 0);
    assert_eq!(run.groups_done, 2);
    assert_eq!(on_spots(&run.crowd, stay, &spots), 45);
    let new_spots: Vec<Option<Location>> = mine.into_iter().map(Some).collect();
    assert_eq!(on_spots(&run.crowd, away, &new_spots), 15);
}

#[test]
fn a_member_stopped_placed_removed_or_told_to_stand_firm_moves_no_other() {
    // Once with the group closed up and at rest, and once 50 ticks after it is
    // done, while it closes up.
    for at_rest in [true, false] {
        let (scene, mut run) = group_scene(&[60], 0, Settings::ClosingUp);
        let (units, spots) = (ids(&run.crowd), run.spots.clone());
        to_done(&scene, &mut run);
        if at_rest {
            run = to_rest(&scene, run, false).0;
        } else {
            run_on(&scene, &mut run, 50);
        }
        let was = places(&run.crowd);
        assert!(run.crowd.stop(units[30]));
        assert!(run.crowd.set_firm(units[31], true));
        assert!(run.crowd.remove(units[32]));
        let off = standing(&scene.mesh, p(FAR, 40_000));
        assert!(run.crowd.place(units[0], off));
        run.was = places(&run.crowd);
        run.spots = self::spots(&run.crowd);
        run.still = 0;

        let (run, reports) = to_rest(&scene, run, false);
        assert_eq!(reports, 0);
        let stay = [&units[1..30], &units[33..]].concat();
        assert_eq!(on_spots(&run.crowd, &stay, &spots), 56);
        if at_rest {
            for id in stay {
                let at = run.crowd.agent(id).unwrap().at.point;
                assert_eq!(at, was[id.index() as usize], "{id:?}");
            }
        }
    }
}
