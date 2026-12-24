//! Sides (`Crowd::set_side`) in big crowds, and groups sent among units that
//! stand.
//!
//! The first part is the five crowd runs of `random`, each on its 12 maps, with
//! every second unit added on one side and the others on another, and nothing
//! done for the units that stand: no ground is laid to be avoided under them.
//! With every unit on one side the same crowds run as `random` runs them, tick
//! for tick.
//!
//! The second part sends a group to the middle of a line or a block of units at
//! rest, and through them, with the scenes of `firm`: the units that stand are
//! those, and the group starts where the walkers of `firm` start. The group is
//! sent as a game sends one: one route from its first member, spots `2 r + 100`
//! mm apart round the goal, shared out by `assign`, and `move_group`, with a new
//! route to its spot for a member that reports, up to 5 times. No setting but
//! those of `CrowdSettings::for_radius`, so that `wait_ticks` and
//! `spot_swap_after` are 0. The group is also sent onto them with spots that
//! keep off them, from `spots_round_where` with `Crowd::taken`, and no ground
//! to be avoided. Each of those runs is then carried on with no new route, to
//! see that it comes to rest. The last test sends the groups onto the units in
//! a crowd of `CrowdSettings::for_groups`.

use super::firm::{Case, ORIGIN, Sort, Stand, World, sorts};
use super::overlap::{Overlaps, Tally};
use super::random::cross_random_maps_turning;
use super::support::*;

// ------------------------------------------------------------ mixed crowds

/// One of the five crowd runs of `random`: 12 maps of 40 units.
#[derive(Clone, Copy)]
struct Run {
    radius: Coord,
    mazes: bool,
    /// How many times a unit that reports is sent again.
    replans: u32,
    ticks: u32,
}

/// Open ground, with no new routes and with them; mazes, without and with; and
/// mazes of units half a gap wide, with new routes.
const RUNS: [Run; 5] = [
    Run {
        radius: 500,
        mazes: false,
        replans: 0,
        ticks: 600,
    },
    Run {
        radius: 500,
        mazes: false,
        replans: 5,
        ticks: 600,
    },
    Run {
        radius: 500,
        mazes: true,
        replans: 0,
        ticks: 700,
    },
    Run {
        radius: 500,
        mazes: true,
        replans: 5,
        ticks: 600,
    },
    Run {
        radius: 250,
        mazes: true,
        replans: 5,
        ticks: 600,
    },
];

impl Run {
    /// How many per cent of the cells of the map of `seed` are blocked.
    fn blocked(self, seed: u64) -> usize {
        if self.mazes { 8 + seed as usize } else { 0 }
    }
}

/// Every map of every run.
fn maps() -> impl Iterator<Item = (Run, u64)> {
    RUNS.into_iter()
        .flat_map(|run| (1..=12).map(move |seed| (run, seed)))
}

/// What came of one map, or of several added up.
#[derive(Default)]
struct Figures {
    /// Units that have arrived when the run's time is up.
    arrived: usize,
    /// Routes given again in that time.
    new_routes: usize,
    /// Over the whole run, with the 100 ticks that `random` runs on for.
    overlaps: Tally,
}

impl Figures {
    fn sum(maps: Vec<Figures>) -> Figures {
        maps.into_iter().fold(Figures::default(), |mut sum, map| {
            sum.arrived += map.arrived;
            sum.new_routes += map.new_routes;
            sum.overlaps.add(map.overlaps);
            sum
        })
    }
}

/// The map of `seed` of `run`, set up and run as `cross_random_maps_turning` in
/// `random` sets it up and runs it, with slowing units, but with the units added
/// first, third and so on put on the first of `sides` and the others on the
/// second, before the first tick. `random` cannot be asked to do that, so the
/// run is copied here, and
/// `crowds_with_every_unit_on_one_side_run_as_random_runs_them` holds the copy
/// to the original.
fn cross(run: Run, seed: u64, sides: [u16; 2]) -> (Figures, Scenario) {
    let radius = run.radius;
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
    let map = Map::random(&mut rng, 20, 14, run.blocked(seed));
    let mesh = map
        .terrain()
        .generate(&Layer::new(radius, 250))
        .expect("the map makes a mesh");
    let mut spots: Vec<Point> = (0..map.blocked.len())
        .filter(|&cell| !map.blocked[cell])
        .map(|cell| map.centre(cell))
        .filter(|&centre| mesh.nearest(centre, 0).is_some_and(|at| at.point == centre))
        .collect();
    let mut take = |spots: &mut Vec<Point>| spots.swap_remove(rng.below(spots.len()));
    let (mut starts, mut goals) = (Vec::new(), Vec::new());
    for _ in 0..40 {
        starts.push(take(&mut spots));
    }
    let mut spots_again: Vec<Point> = starts.clone();
    spots_again.extend(spots);
    for _ in 0..40 {
        goals.push(take(&mut spots_again));
    }
    let plans: Vec<Plan> = (0..40)
        .map(|k| Plan {
            letter: char::from_u32(0x100 + k as u32).unwrap(),
            start: starts[k],
            goal: Some(goals[k]),
            weight: 1,
        })
        .collect();
    let config = Config {
        radius,
        limits: Some(Kinematics {
            radius,
            turning: Turning::Slowing,
            ..typical_limits()
        }),
        ..Config::default()
    };
    let mut scenario = Scenario::new(map, mesh, plans, config);
    for k in 0..40 {
        let id = scenario.units[k].id;
        assert!(scenario.crowd.set_side(id, sides[k % 2]));
    }

    let mut figures = Figures::default();
    let mut sent = [0; 40];
    let mut read = 0;
    for _ in 0..run.ticks {
        scenario.step();
        let fresh: Vec<Event> = scenario.events[read..]
            .iter()
            .map(|&(_, event)| event)
            .collect();
        read = scenario.events.len();
        for event in fresh {
            if let Event::Stalled(id) | Event::NeedsRoute(id) = event {
                let k = scenario
                    .units
                    .iter()
                    .position(|unit| unit.id == id)
                    .unwrap();
                if sent[k] < run.replans && scenario.send(k) {
                    sent[k] += 1;
                    figures.new_routes += 1;
                }
            }
        }
    }
    figures.arrived = (0..40)
        .filter(|&k| scenario.status(k) == Some(Status::Arrived))
        .count();
    for _ in 0..100 {
        scenario.step();
    }
    figures.overlaps = Overlaps::of(&scenario).tally();
    (figures, scenario)
}

/// The first tick at which two runs of a map are not the same, in their units
/// or in their events.
fn differs(a: &Scenario, b: &Scenario) -> Option<u64> {
    assert_eq!(a.trace.len(), b.trace.len());
    let unit = a.trace.iter().zip(&b.trace).position(|(a, b)| a != b);
    let event = (a.events != b.events).then(|| {
        let first = a.events.iter().zip(&b.events).find(|(a, b)| a != b);
        first.map_or(a.tick, |(a, b)| a.0.min(b.0))
    });
    unit.map(|tick| tick as u64).into_iter().chain(event).min()
}

#[test]
fn crowds_of_two_sides_cross_open_ground_and_mazes_with_no_help() {
    // 2400 units, with a unit at rest of the other side in the way of each
    // other one as a matter of course, and nothing laid under it. Measured:
    // 1647 arrive (1760 with every unit on one side), on 837 new routes (542),
    // 33 pairs are 50 mm deep and 19 are 100 mm deep (4 and 0), and the most
    // that any two stayed overlapped for half a second is 715 mm (73 mm).
    let sum = Figures::sum(on_threads(maps(), |(run, seed)| cross(run, seed, [1, 2]).0));
    assert!(sum.arrived >= 1600, "{} of 2400 arrived", sum.arrived);
    assert!(
        sum.overlaps.pairs100 <= 40,
        "{} pairs 100 mm deep",
        sum.overlaps.pairs100
    );
    assert!(
        sum.overlaps.worst <= 750.0,
        "{:.1} mm held",
        sum.overlaps.worst
    );
}

#[test]
fn crowds_with_every_unit_on_one_side_run_as_random_runs_them() {
    // On side 7, whatever the number: each map is what `random` itself runs,
    // tick for tick and event for event, and the figures over the five runs are
    // those of crowds with no sides set.
    let sum = Figures::sum(on_threads(maps(), |(run, seed)| {
        let (figures, ours) = cross(run, seed, [7, 7]);
        let mut theirs = None;
        cross_random_maps_turning(
            run.radius,
            |seed| run.blocked(seed),
            run.replans,
            run.ticks,
            Turning::Slowing,
            seed..=seed,
            &mut |scenario| theirs = Some(scenario),
        );
        let theirs = theirs.expect("one map is run");
        assert_eq!(differs(&ours, &theirs), None, "seed {seed}");
        figures
    }));
    let overlaps = sum.overlaps;
    assert_eq!(
        (
            sum.arrived,
            sum.new_routes,
            overlaps.pairs50,
            overlaps.pairs100
        ),
        (1760, 542, 4, 0)
    );
    // 73.0 mm to the tenth of a millimetre.
    assert!(
        (overlaps.worst - 73.0).abs() < 0.05,
        "{:.3} mm held",
        overlaps.worst
    );
}

#[test]
fn crowds_of_two_sides_run_the_same_twice() {
    // One of the mazes with new routes.
    let [first, second] =
        <[Scenario; 2]>::try_from(on_threads([(), ()], |()| cross(RUNS[3], 1, [1, 2]).1))
            .ok()
            .expect("two runs");
    assert_eq!(differs(&first, &second), None);
}

// ------------------------------------------------------------ groups

/// Where a group is sent: to the middle of the units that stand, or 60 r east
/// of it, through them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum To {
    Onto,
    Through,
}

/// What came of a group sent at units that stand, or of several added up.
/// Lengths are in millimetres.
#[derive(Debug, Default, PartialEq)]
struct Sent {
    members: usize,
    /// Members whose spot is less than 2 r from where a unit stands, so that a
    /// member on its spot would overlap it, and those of them that ended
    /// arrived.
    on_a_unit: usize,
    on_a_unit_arrived: usize,
    /// Spots inside the square under a unit that stands.
    in_a_square: usize,
    /// Places of the lattice refused because `Crowd::taken` says that they
    /// are.
    refused: usize,
    arrived: usize,
    /// How many groups reported `GroupArrived`.
    groups_arrived: usize,
    /// The most that a unit that stands was from its place, in any tick.
    moved: i64,
    /// The most that a member was inside a unit that stands, in any tick and at
    /// the end, and that two members were inside each other.
    deepest: i64,
    inside: i64,
    deepest_mates: i64,
    inside_mates: i64,
    /// Where the spots are made round, from the goal.
    off_goal: i64,
    /// Groups for whose goal `find_path_toward` with a reach of 500 gives
    /// `GoalOffMesh`.
    off_mesh: usize,
}

impl Sent {
    fn add(mut self, other: &Sent) -> Sent {
        self.members += other.members;
        self.on_a_unit += other.on_a_unit;
        self.on_a_unit_arrived += other.on_a_unit_arrived;
        self.in_a_square += other.in_a_square;
        self.refused += other.refused;
        self.arrived += other.arrived;
        self.groups_arrived += other.groups_arrived;
        self.moved = self.moved.max(other.moved);
        self.deepest = self.deepest.max(other.deepest);
        self.inside = self.inside.max(other.inside);
        self.deepest_mates = self.deepest_mates.max(other.deepest_mates);
        self.inside_mates = self.inside_mates.max(other.inside_mates);
        self.off_goal = self.off_goal.max(other.off_goal);
        self.off_mesh += other.off_mesh;
        self
    }
}

/// How deep the deepest of the pairs of `a` and `b` is, for units `together`
/// millimetres across the two.
fn deepest(a: &[Point], b: impl Fn(usize) -> Vec<Point>, together: i64) -> i64 {
    let mut worst = 0;
    for (k, &first) in a.iter().enumerate() {
        for second in b(k) {
            if dist_sq(first, second) < together * together {
                worst = worst.max(together - dist(first, second));
            }
        }
    }
    worst
}

/// How the spots of a group are chosen.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Spots {
    /// With `spots_round`, from the mesh alone.
    OfTheMesh,
    /// With `spots_round_where`, leaving out each place that `Crowd::taken`
    /// says is taken for a unit of the group's radius and side.
    OffTheStanding,
}

/// Where a group of units of radius `r` is sent.
fn goal_of(r: Coord, to: To) -> Point {
    let middle = p(100 * r, 80 * r);
    match to {
        To::Onto => middle,
        To::Through => p(middle.x + 60 * r, middle.y),
    }
}

/// The spots for the walkers of `world`, `r` in radius and not yet ticked,
/// round `goal`: one for each, 2 r + 100 mm apart. And how many places were
/// refused.
fn spots_of(world: &World, r: Coord, goal: Point, spots: Spots) -> (Vec<Location>, usize) {
    let (mesh, crowd) = (&world.mesh, &world.crowd);
    let first = world.walkers[0].id;
    let from = crowd.agent(first).unwrap().at;
    let side = crowd.side(first).unwrap();
    let mut refused = 0;
    let found = mesh.spots_round_where(from, goal, world.walkers.len(), 2 * r + 100, |place| {
        let taken = spots == Spots::OffTheStanding && crowd.taken(&[mesh], 0, place, r, side);
        refused += usize::from(taken);
        !taken
    });
    (found, refused)
}

/// Sends the walkers of a case of `firm` as one group to `to`, among the units
/// that stand as `stand` says, and runs it for the case's time.
fn send_group(sort: Sort, case: Case, stand: Stand, to: To) -> Sent {
    send_group_in(sort, case, stand, to).0
}

/// `send_group`, and also the world as it is when the case's time is up.
fn send_group_in(sort: Sort, case: Case, stand: Stand, to: To) -> (Sent, World) {
    send_group_with(sort, case, stand, to, Spots::OfTheMesh)
}

/// `send_group_in`, with the spots chosen as `how` says.
fn send_group_with(sort: Sort, case: Case, stand: Stand, to: To, how: Spots) -> (Sent, World) {
    let r = sort.limits.radius;
    // The ground of the case: open, 200 r by 160 r, and where the case's routes
    // go round, with a square of half a side of 2.5 r to be avoided under each
    // unit that stands.
    let mut world = World::new(sort, case, stand, ORIGIN);
    let members: Vec<AgentId> = world.walkers.iter().map(|walker| walker.id).collect();
    let posts = world.posts.clone();
    let goal = goal_of(r, to);
    let (spots, refused) = spots_of(&world, r, goal, how);
    let mesh = &world.mesh;
    let crowd = &mut world.crowd;
    let place = |crowd: &Crowd, id: AgentId| crowd.agent(id).unwrap().at.point;

    // As a game sends a group: one route from the first member, spots 2 r +
    // 100 mm apart round the goal, and `assign`. The route reaches as far as
    // `spots_round` looks for the centre of the spots, 100 m, and ends there.
    let from = crowd.agent(members[0]).unwrap().at;
    let short = mesh.find_path_toward(from.point, goal, 500);
    let route = mesh.find_path_toward(from.point, goal, 100_000).unwrap();
    // The same route, to the same place, as to the centre that the spots are
    // made round.
    let centre = mesh.nearest_reachable(from, goal, 100_000).unwrap();
    let to_centre = mesh.find_path_between(from, centre).unwrap();
    assert_eq!(route.points, to_centre.points);
    assert_eq!(spots.len(), members.len(), "a spot for each");
    let starts: Vec<Point> = members.iter().map(|&id| place(crowd, id)).collect();
    let there: Vec<Point> = spots.iter().map(|spot| spot.point).collect();
    let mine: Vec<Location> = assign(&starts, &there).iter().map(|&k| spots[k]).collect();
    crowd.move_group(&[mesh], &members, route, &mine).unwrap();

    let together = 2 * i64::from(r);
    let half = 5 * r / 2;
    let on_a_unit: Vec<bool> = mine
        .iter()
        .map(|spot| {
            posts
                .iter()
                .any(|&post| dist_sq(spot.point, post) < together * together)
        })
        .collect();
    let in_a_square = mine
        .iter()
        .filter(|spot| {
            posts.iter().any(|&post| {
                (spot.point.x - post.x).abs() < half && (spot.point.y - post.y).abs() < half
            })
        })
        .count();
    let mut sent = Sent {
        members: members.len(),
        on_a_unit: on_a_unit.iter().filter(|&&on| on).count(),
        in_a_square,
        refused,
        off_goal: dist(centre.point, goal),
        off_mesh: usize::from(matches!(short, Err(PathError::GoalOffMesh))),
        ..Sent::default()
    };
    // A short reach fails for nothing else, and only where the spots are made
    // round a place beyond it.
    assert_eq!(short.is_ok(), sent.off_goal <= 500, "{}", sort.name(case));

    // The units that stand were added first.
    let standing: Vec<AgentId> = crowd
        .agents()
        .map(|(id, _)| id)
        .filter(|id| !members.contains(id))
        .collect();
    assert_eq!(standing.len(), posts.len());
    let mut new_routes = vec![0; members.len()];
    let mut events = Vec::new();
    for _ in 0..case.ticks() {
        crowd.tick(&[mesh], &mut events);
        for &event in &events {
            match event {
                Event::GroupArrived(_) => sent.groups_arrived += 1,
                // README, New routes for members, up to 5 times each.
                Event::Stalled(id) | Event::NeedsRoute(id) => {
                    let k = members.iter().position(|&member| member == id).unwrap();
                    let here = crowd.agent(id).unwrap().at;
                    let spot = crowd.spot(id).expect("still in the group");
                    if new_routes[k] < 5
                        && let Some(path) = mesh.find_path_between(here, spot)
                    {
                        assert!(crowd.set_member_route(id, path));
                        new_routes[k] += 1;
                    }
                }
                _ => {}
            }
        }
        let stand: Vec<Point> = standing.iter().map(|&id| place(crowd, id)).collect();
        let walk: Vec<Point> = members.iter().map(|&id| place(crowd, id)).collect();
        for (&at, &post) in stand.iter().zip(&posts) {
            sent.moved = sent.moved.max(dist(at, post));
        }
        sent.inside = deepest(&walk, |_| stand.clone(), together);
        sent.deepest = sent.deepest.max(sent.inside);
        sent.inside_mates = deepest(&walk, |k| walk[k + 1..].to_vec(), together);
        sent.deepest_mates = sent.deepest_mates.max(sent.inside_mates);
    }

    for (k, &id) in members.iter().enumerate() {
        let view = crowd.agent(id).unwrap();
        if view.status == Some(Status::Arrived) {
            sent.arrived += 1;
            sent.on_a_unit_arrived += usize::from(on_a_unit[k]);
        } else {
            // What did not arrive has given up: it is at rest, on no route,
            // and makes way as a unit at rest does.
            assert_eq!(
                view.status,
                Some(Status::Stalled),
                "{}: member {k}",
                sort.name(case)
            );
        }
    }
    (sent, world)
}

/// How many ticks a crowd is run on for after a group's time is up, with no new
/// route, and how many of the last of them no unit should change place in.
const ON: u32 = 4000;
const LAST: u32 = 500;

/// Runs the crowd of `world` on for `ON` ticks with no new route. Returns the
/// units that changed place, in millimetres, in any of the last `LAST` of them,
/// by the order in which they were added, those that stand first.
///
/// The tests of groups below run on so each of 40 runs: the eight scenes,
/// onto the units that stand and through them, on straight routes and on
/// routes round the squares, and onto them once more with spots that keep off
/// them. None has such a unit. With 0.10.0 a unit still changed place in 20 of
/// the first 32, 80 units in all; and in 1 of them, 7 units, with no rule for
/// a home that is covered (see
/// `a_member_pushed_off_its_spot_by_units_of_another_side_comes_to_rest`).
fn run_on(world: &mut World) -> Vec<usize> {
    let places =
        |crowd: &Crowd| -> Vec<Point> { crowd.agents().map(|(_, unit)| unit.at.point).collect() };
    let mut watch = Watch::new(places(&world.crowd));
    let mut events = Vec::new();
    for _ in 0..ON {
        world.crowd.tick(&[&world.mesh], &mut events);
        watch.tick(places(&world.crowd));
    }
    watch.moving(LAST)
}

/// Eight of the 30 scenes of `firm` that are a line or a block (5 of them for
/// each of its 6 sorts), so that these tests stay short: every kind and both
/// ways of turning, lines and blocks, gaps of 1, 3 and 6 r, and the scenes in
/// which a group sent onto the units that stand got deepest into them and into
/// itself. Each is a sort of `firm`, by its place in `sorts`, and a line or a
/// block with its gap in radii. All 30 were run once, outside the suite; the
/// README says which of its figures are from that run.
const SCENES: [(usize, Shape, i32); 8] = [
    (0, Shape::Block, 1),
    (1, Shape::Line, 6),
    (2, Shape::Line, 1),
    (3, Shape::Block, 3),
    (4, Shape::Line, 1),
    (4, Shape::Block, 3),
    (5, Shape::Block, 1),
    (5, Shape::Line, 3),
];

#[derive(Clone, Copy, Debug)]
enum Shape {
    Line,
    Block,
}

/// Each of `SCENES`, with ground to be avoided under the units that stand if
/// `round`, run as `f` says.
fn in_every_scene<R: Send>(round: bool, f: impl Fn(Sort, Case) -> R + Sync) -> Vec<R> {
    let sorts = sorts();
    let scenes = SCENES.map(|(sort, shape, gap)| {
        let case = match shape {
            Shape::Line => Case::Line { gap, round },
            Shape::Block => Case::Block { gap, round },
        };
        (sorts[sort], case)
    });
    on_threads(scenes, |(sort, case)| f(sort, case))
}

fn total(sent: &[Sent]) -> Sent {
    sent.iter().fold(Sent::default(), Sent::add)
}

/// The group on a side of its own, and the units that stand on another.
const SIDES: Stand = Stand::Sides(1, 2);

#[test]
fn a_group_sent_onto_units_that_stand_moves_none_and_gets_no_spot_that_one_holds() {
    let sent = in_every_scene(false, |sort, case| {
        let (of_another_side, mut world) = send_group_in(sort, case, SIDES, To::Onto);
        let of_its_own_side = send_group(sort, case, Stand::Firm, To::Onto);
        let name = sort.name(case);
        // To the group, units at rest of another side are what firm units are.
        assert_eq!(of_another_side, of_its_own_side, "{name}");
        assert_eq!(of_another_side.moved, 0, "{name}: a unit that stands moved");
        // The spots know nothing of units, so some are taken in every scene, and
        // no group is done.
        assert!(of_another_side.on_a_unit > 0, "{name}");
        assert_eq!(of_another_side.groups_arrived, 0, "{name}");
        assert_eq!(run_on(&mut world), [], "{name}: not at rest");
        of_another_side
    });
    let sent = total(&sent);
    // Measured: 86 of the 196 spots are on a unit that stands. Of those
    // members 2 say `Arrived` (and end 4.3 and 4.6 m from their spots); the
    // other 84 end `Stalled`, at rest, after their 5 new routes.
    assert_eq!((sent.on_a_unit, sent.members), (86, 196));
    assert!(sent.on_a_unit_arrived <= 2, "{sent:?}");
    assert!(sent.arrived >= 88, "{sent:?}");
    // A unit that stands is not a wall. These are what was measured.
    assert!(sent.deepest <= 2049, "{sent:?}");
    assert!(sent.inside <= 1465, "{sent:?}");
    assert!(sent.deepest_mates <= 2599, "{sent:?}");
    assert!(sent.inside_mates <= 1994, "{sent:?}");
}

#[test]
fn a_group_sent_onto_units_that_stand_with_spots_off_them_mostly_gets_in() {
    let sent = in_every_scene(false, |sort, case| {
        let how = Spots::OffTheStanding;
        let (sent, mut world) = send_group_with(sort, case, SIDES, To::Onto, how);
        let (of_its_own_side, _) = send_group_with(sort, case, Stand::Firm, To::Onto, how);
        let name = sort.name(case);
        // The spots, and so the run, are the same among firm units.
        assert_eq!(sent, of_its_own_side, "{name}");
        assert_eq!(sent.moved, 0, "{name}: a unit that stands moved");
        assert_eq!(sent.on_a_unit, 0, "{name}: a spot is on a unit that stands");
        assert_eq!(run_on(&mut world), [], "{name}: not at rest");
        sent
    });
    let sent = total(&sent);
    // Measured: no spot is on a unit that stands, where 86 of the 196 are
    // without the test, and 172 places are refused. 153 of the 196 arrive (88
    // without), and 2 of the 8 groups are done (none without).
    assert_eq!((sent.on_a_unit, sent.members, sent.refused), (0, 196, 172));
    assert!(sent.arrived >= 148, "{sent:?}");
    assert!(sent.groups_arrived >= 2, "{sent:?}");
    // A unit that stands is not a wall. These are what was measured.
    assert!(sent.deepest <= 2363, "{sent:?}");
    assert!(sent.inside <= 1, "{sent:?}");
    assert!(sent.deepest_mates <= 2314, "{sent:?}");
    assert!(sent.inside_mates <= 1, "{sent:?}");
}

#[test]
fn a_group_sent_through_units_that_stand_keeps_its_spots_with_the_test() {
    // Far past the units that stand no place is taken: the spots are those of
    // `spots_round`, so these runs are those of
    // `a_group_sent_through_units_that_stand_moves_none_of_them`.
    in_every_scene(false, |sort, case| {
        let r = sort.limits.radius;
        let world = World::new(sort, case, SIDES, ORIGIN);
        let goal = goal_of(r, To::Through);
        let (with_the_test, refused) = spots_of(&world, r, goal, Spots::OffTheStanding);
        let (without, _) = spots_of(&world, r, goal, Spots::OfTheMesh);
        assert_eq!(
            (refused, with_the_test),
            (0, without),
            "{}",
            sort.name(case)
        );
    });
}

#[test]
fn a_group_sent_onto_avoided_ground_under_units_that_stand_gets_spots_clear_of_them() {
    let sent = in_every_scene(true, |sort, case| {
        let (sent, mut world) = send_group_in(sort, case, SIDES, To::Onto);
        let name = sort.name(case);
        assert_eq!(sent.moved, 0, "{name}: a unit that stands moved");
        assert_eq!((sent.on_a_unit, sent.in_a_square), (0, 0), "{name}");
        assert_eq!(run_on(&mut world), [], "{name}: not at rest");
        sent
    });
    let sent = total(&sent);
    // Measured: 165 of the 196 arrive, and 1 of the 8 groups is done.
    assert!(sent.arrived >= 165, "{sent:?}");
    assert!(sent.groups_arrived >= 1, "{sent:?}");
    // The spots are made round the nearest ground that is not to be avoided,
    // which is up to 43.75 m from the goal: in 7 of the 8 scenes further than
    // the 500 mm that `find_path_toward` is given in the README's example of a
    // group.
    assert_eq!((sent.off_mesh, sent.off_goal), (7, 43_750));
    assert!(sent.deepest <= 1070, "{sent:?}");
    assert!(sent.inside <= 1, "{sent:?}");
    assert!(sent.deepest_mates <= 1985, "{sent:?}");
    assert!(sent.inside_mates <= 1975, "{sent:?}");
}

#[test]
fn a_group_sent_through_units_that_stand_moves_none_of_them() {
    let straight = in_every_scene(false, |sort, case| {
        let (of_another_side, mut world) = send_group_in(sort, case, SIDES, To::Through);
        let of_its_own_side = send_group(sort, case, Stand::Firm, To::Through);
        let name = sort.name(case);
        assert_eq!(of_another_side, of_its_own_side, "{name}");
        assert_eq!(of_another_side.moved, 0, "{name}: a unit that stands moved");
        assert_eq!(of_another_side.on_a_unit, 0, "{name}");
        assert_eq!(run_on(&mut world), [], "{name}: not at rest");
        of_another_side
    });
    let round = in_every_scene(true, |sort, case| {
        let (sent, mut world) = send_group_in(sort, case, SIDES, To::Through);
        let name = sort.name(case);
        assert_eq!(sent.moved, 0, "{name}: a unit that stands moved");
        assert_eq!((sent.on_a_unit, sent.in_a_square), (0, 0), "{name}");
        assert_eq!(run_on(&mut world), [], "{name}: not at rest");
        sent
    });
    // On straight routes and on routes round the squares: measured, 161 and 183
    // of the 196 arrive, and 1 and 2 of the 8 groups are done. A unit that
    // stands is not a wall, and the ceilings are what was measured.
    let (straight, round) = (total(&straight), total(&round));
    assert!(straight.arrived >= 161, "{straight:?}");
    assert!(round.arrived >= 183, "{round:?}");
    assert!(straight.groups_arrived >= 1, "{straight:?}");
    assert!(round.groups_arrived >= 2, "{round:?}");
    assert!(straight.deepest <= 1938, "{straight:?}");
    assert!(round.deepest <= 714, "{round:?}");
    assert!(
        straight.inside <= 1 && round.inside <= 1,
        "{straight:?} {round:?}"
    );
    assert!(straight.deepest_mates <= 2527, "{straight:?}");
    assert!(round.deepest_mates <= 2230, "{round:?}");
    assert!(straight.inside_mates <= 1909, "{straight:?}");
    assert!(round.inside_mates <= 1, "{round:?}");
}

#[test]
fn a_member_pushed_off_its_spot_by_units_of_another_side_comes_to_rest() {
    // Units 3.5 m in radius. A member's spot lies 5.25 m from each of two
    // units of another side at rest, so a member on it overlaps each by
    // 1.75 m. It can get within `arrive_reach` of the spot, and is then pushed
    // off by the two, which take none of the push: a try that succeeds, so its
    // patience never runs out. It waits while they are on its spot, and in the
    // end no unit moves. With a member of an open group stopping when its
    // patience runs out, but no rule for a home that is covered, 7 units
    // changed place in the last 500 ticks: the member and two more in 395 to
    // 499 of them, and four in 1 to 19. With 0.10.0 they were 7 too: three in
    // 417 to 498 ticks, and four in 2 to 5.
    let (sort, case) = (
        sorts()[4],
        Case::Line {
            gap: 1,
            round: false,
        },
    );
    let (_, mut world) = send_group_in(sort, case, SIDES, To::Onto);
    assert_eq!(run_on(&mut world), [], "{}", sort.name(case));
    // The member, which was added after the 8 that stand, waits 4630 mm from
    // its spot, which stays its home.
    let (id, unit) = world.crowd.agents().nth(13).unwrap();
    assert_eq!(dist(unit.at.point, world.crowd.home(id).unwrap()), 4630);
}

// --------------------------------------------------- groups with `for_groups`
//
// The groups above that are sent onto the units that stand, on straight routes
// and on routes round the squares, in a crowd of `CrowdSettings::for_groups` for
// the radius of its units (the units of a crowd being all of one size here):
// `wait_ticks` at 300, `spot_swap_after` at 20, `beside_reach` at 16 radii (8,
// 32 and 56 m for the three sizes), `retries` at 8 and `retry_cap` at 4,
// arriving beside early after 20 ticks within 8 radii, and closing up every 100
// ticks, 24 times. A member that would stall, or has got no nearer for 20
// ticks, in sight of its spot and within the reach of it, held off it by units
// at rest, arrives where it stands (see the crate's `Arriving beside`).
//
// The groups sent through the units that stand are left out for what their 16
// runs cost. Measured once with them, with these settings and a harness that is
// not in the repository, with new routes from the game as here: on straight
// routes 172 of 196 members arrive and 5 of the 8 groups are done, with 49 new
// routes (170, 5 and 160 with the three settings that `for_groups` had in
// 0.11.0), and round the squares 195 arrive and 7 groups are done, with 2 (195,
// 7 and 14).

/// What came of a group that arrives beside its spots, or of several added up.
#[derive(Debug, Default, PartialEq)]
struct BesideSent {
    members: usize,
    arrived: usize,
    /// How many groups reported `GroupArrived`.
    groups_arrived: usize,
    /// Routes given again in the case's time.
    new_routes: usize,
    /// Members whose `Arrived` came further than `follow.arrive_reach` from
    /// their spot: those that arrived beside it.
    beside: usize,
    /// How far from its spot the furthest of those was then, in millimetres.
    furthest: i64,
    /// Members that arrived, and in the same tick were taken by a later member
    /// to swap spots with, so that their home was another when they said so.
    swapped_as_they_arrived: usize,
}

impl BesideSent {
    fn add(mut self, other: &BesideSent) -> BesideSent {
        self.members += other.members;
        self.arrived += other.arrived;
        self.groups_arrived += other.groups_arrived;
        self.new_routes += other.new_routes;
        self.beside += other.beside;
        self.furthest = self.furthest.max(other.furthest);
        self.swapped_as_they_arrived += other.swapped_as_they_arrived;
        self
    }
}

/// Sends the walkers of a case of `firm` as one group onto the units that
/// stand, as `send_group_in` does, but in a crowd of `settings`, and
/// runs it until it is at rest: until no unit has changed place, and nothing
/// has been said, for `LAST` ticks in a row. A new route is given only in the
/// case's time, and the run must be at rest within `ON` ticks after it.
///
/// Every wait of a unit that stands still is shorter: a unit on its way reports
/// within `wait_ticks` and `stall_ticks`, 400 ticks, and one going home gives
/// up within `home_patience`, 200; and a pairing of closing up comes every 100
/// ticks. With `retries` a report becomes a route up to 8 times, so a unit that
/// cannot move could be waiting yet when the run is called at rest: the test
/// below asks that every member has arrived. The run is not carried on further:
/// the case's time and then `ON` ticks for each of the 16 runs would add about
/// 9 thousand million instructions to the suite.
///
/// It checks at each `Arrived` that the unit is no further from its home than
/// `beside_reach` or `follow.arrive_reach`. A member that arrives may, later in
/// the same tick, be taken by a mate to swap spots with, and its home is then
/// the mate's old spot: for such a member the check is against the spot it
/// arrived at.
///
/// With what arrived it gives the reports, `Stalled` and `NeedsRoute`, and the
/// tick of the last `GroupArrived`, 0 if there was none.
fn send_group_beside_with(
    sort: Sort,
    case: Case,
    settings: CrowdSettings,
) -> (BesideSent, usize, u64) {
    let r = sort.limits.radius;
    let arrive_reach = i64::from(settings.follow.arrive_reach);
    let reach = i64::from(settings.beside_reach);
    let mut world = World::with_settings(sort, case, SIDES, ORIGIN, settings);
    let members: Vec<AgentId> = world.walkers.iter().map(|walker| walker.id).collect();
    let mesh = &world.mesh;
    let crowd = &mut world.crowd;
    let goal = goal_of(r, To::Onto);
    let from = crowd.agent(members[0]).unwrap().at;
    let route = mesh.find_path_toward(from.point, goal, 100_000).unwrap();
    let spots = mesh.spots_round(from, goal, members.len(), 2 * r + 100);
    assert_eq!(spots.len(), members.len(), "a spot for each");
    let starts: Vec<Point> = members
        .iter()
        .map(|&id| crowd.agent(id).unwrap().at.point)
        .collect();
    let there: Vec<Point> = spots.iter().map(|spot| spot.point).collect();
    let mine: Vec<Location> = assign(&starts, &there).iter().map(|&k| spots[k]).collect();
    crowd.move_group(&[mesh], &members, route, &mine).unwrap();

    let mut sent = BesideSent {
        members: members.len(),
        ..BesideSent::default()
    };
    let mut new_routes = vec![0; members.len()];
    let (mut reports, mut done_at) = (0, 0);
    let mut events = Vec::new();
    let places =
        |crowd: &Crowd| -> Vec<Point> { crowd.agents().map(|(_, unit)| unit.at.point).collect() };
    let (mut was, mut still) = (places(crowd), 0);
    for tick in 1..=case.ticks() + u64::from(ON) {
        let spots: Vec<Option<Location>> = members.iter().map(|&id| crowd.spot(id)).collect();
        crowd.tick(&[mesh], &mut events);
        for &event in &events {
            reports += usize::from(matches!(event, Event::Stalled(_) | Event::NeedsRoute(_)));
            match event {
                Event::Arrived(id) => {
                    let k = members.iter().position(|&member| member == id).unwrap();
                    let spot = spots[k].expect("a member").point;
                    let at = crowd.agent(id).unwrap().at.point;
                    let mut home = crowd.home(id).expect("a unit that arrived");
                    if home != spot {
                        sent.swapped_as_they_arrived += 1;
                        home = spot;
                    }
                    let apart = dist(at, home);
                    assert!(
                        apart <= reach.max(arrive_reach),
                        "{}: {id:?} arrived {apart} mm off at tick {tick}",
                        sort.name(case)
                    );
                    if apart > arrive_reach {
                        sent.beside += 1;
                        sent.furthest = sent.furthest.max(apart);
                    }
                }
                Event::GroupArrived(_) => {
                    sent.groups_arrived += 1;
                    done_at = tick;
                }
                // README, New routes for members, up to 5 times each.
                Event::Stalled(id) | Event::NeedsRoute(id) if tick <= case.ticks() => {
                    let k = members.iter().position(|&member| member == id).unwrap();
                    let here = crowd.agent(id).unwrap().at;
                    let spot = crowd.spot(id).expect("still in the group");
                    if new_routes[k] < 5
                        && let Some(path) = mesh.find_path_between(here, spot)
                    {
                        assert!(crowd.set_member_route(id, path));
                        new_routes[k] += 1;
                        sent.new_routes += 1;
                    }
                }
                Event::Stalled(_) | Event::NeedsRoute(_) | Event::Corner { .. } => {}
            }
        }
        let now = places(crowd);
        still = if now == was && events.is_empty() {
            still + 1
        } else {
            0
        };
        was = now;
        if still == LAST {
            break;
        }
    }
    assert_eq!(still, LAST, "{}: not at rest", sort.name(case));
    sent.arrived = members
        .iter()
        .filter(|&&id| crowd.agent(id).unwrap().status == Some(Status::Arrived))
        .count();
    (sent, reports, done_at)
}

#[test]
fn groups_sent_onto_units_that_stand_are_done_with_for_groups() {
    // The 16 runs: the 8 scenes, on straight routes and on routes round the
    // squares. Measured: all 392 members arrive and all 16 groups are done,
    // with no report, so that no route comes from the game; 202 of them arrive
    // beside their spots, the furthest 27.7 m off. With the three settings that
    // `for_groups` had in 0.11.0, `wait_ticks`, `spot_swap_after` and
    // `beside_reach`, they arrive on 10 new routes from the game, 147 beside,
    // the furthest 24.2 m off. With the two switches and no reach, 309 arrive
    // and 6 groups are done; with none of the three, 253 arrive and 1 group is
    // done. (The figures of other settings were measured once.)
    let sorts = sorts();
    let runs = [false, true].map(|round| {
        in_every_scene(round, |sort, case| {
            let settings = CrowdSettings::for_groups(sort.limits.radius);
            let (sent, reports, done_at) = send_group_beside_with(sort, case, settings);
            assert_eq!(reports, 0, "{}: a report", sort.name(case));
            (sort.name(case), sent, done_at)
        })
    });
    let totals = runs.each_ref().map(|runs| {
        runs.iter()
            .fold(BesideSent::default(), |total, (_, sent, _)| total.add(sent))
    });
    let expected = |arrived, groups_arrived, new_routes, beside, furthest, swapped| BesideSent {
        members: 196,
        arrived,
        groups_arrived,
        new_routes,
        beside,
        furthest,
        swapped_as_they_arrived: swapped,
    };
    // On straight routes, then round the squares.
    assert_eq!(
        totals,
        [
            expected(196, 8, 0, 132, 27_722, 5),
            expected(196, 8, 0, 70, 23_085, 7),
        ]
    );
    // The floors, a little under what was measured, for a change that moves
    // the counts above: at least 385 of the 392 members arrive, and 15 of the
    // 16 groups are done.
    let arrived: usize = totals.iter().map(|sent| sent.arrived).sum();
    let groups: usize = totals.iter().map(|sent| sent.groups_arrived).sum();
    assert!(arrived >= 385 && groups >= 15, "{arrived} {groups}");

    // Three of the runs: the members, those that arrive beside their spots, the
    // furthest of them in millimetres, the swaps of spots in the ticks in which
    // members arrive, and the tick in which the group is done. In them no member
    // arrives further off than the early test reaches, 8 radii. Without
    // the early test, with all else as `for_groups` has it but `retry_cap`, they
    // were done in ticks 844, 440 and 1,442 (measured once).
    let run_of = |round: bool, sort: usize, gap: i32, block: bool| {
        let case = if block {
            Case::Block { gap, round }
        } else {
            Case::Line { gap, round }
        };
        let name = sorts[sort].name(case);
        let found = runs[usize::from(round)]
            .iter()
            .find(|(run, ..)| *run == name);
        let &(_, ref sent, done_at) = found.expect("one of the 16");
        let figures = (
            sent.members,
            sent.beside,
            sent.furthest,
            sent.swapped_as_they_arrived,
            done_at,
        );
        let settings = CrowdSettings::for_groups(sorts[sort].limits.radius);
        assert!(
            sent.furthest <= i64::from(settings.beside_early_reach),
            "{name}: {} mm off",
            sent.furthest
        );
        figures
    };
    assert_eq!(
        [
            // Without it, 13 members arrive beside their spots and the
            // furthest 14.4 m off: the most that the early test adds to the
            // furthest arrival of any of the 16.
            run_of(false, 4, 3, true),
            // Without it no member arrives beside its spot.
            run_of(false, 1, 6, false),
            // Round the squares. Without it: 5 beside, the furthest 6.9 m off.
            run_of(true, 5, 3, false),
        ],
        [
            (25, 15, 27_722, 0, 602),
            (24, 9, 2_862, 1, 339),
            (24, 12, 12_488, 1, 1_055),
        ]
    );
}
