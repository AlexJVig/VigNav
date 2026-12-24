//! Sides (`Crowd::set_side`): a unit at rest, neither on a route that is still
//! moving nor walking home, makes room for units of its own side only. To a
//! unit of another side that is on its way it is what a unit that stands firm
//! is: it does not give way to it and takes none of a push from it. Of the
//! units of other sides it keeps in view those that will not move for it, one
//! that stands firm and one that has been at rest longer than it, and goes
//! round them; the others it leaves out before it picks its nearest. Units on
//! their way take no notice of sides, and the numbers mean nothing but which
//! units are of one side.
//!
//! The scenes of walkers that go past units that stand are those of `firm`,
//! with the units that stand on side 1 and the walkers on side 2. The two
//! armies are those of `examples/timing.rs`, and the crowd in a maze is one of
//! `random`.

use super::firm::{
    Case, HOME, ORIGIN, Sort, Stand, World, add, every_sort, ground, passed, place, send, sorts,
};
use super::support::*;

/// The units that stand on side 1, the walkers on side 2.
const SIDES: Stand = Stand::Sides(1, 2);

// ------------------------------------------------------------ as firm

/// The 138 cases of `firm`.
fn cases() -> Vec<(Sort, Case)> {
    let passes = [0, 1, 2, 3]
        .into_iter()
        .flat_map(|k| [0, 5].map(|replans| Case::Pass { k, replans }));
    let goals = [0, 1, 2, 3, 4].map(|k| Case::GoalTaken { k });
    let through = [false, true].into_iter().flat_map(|round| {
        let lines = [1, 3, 6].map(|gap| Case::Line { gap, round });
        let blocks = [1, 3].map(|gap| Case::Block { gap, round });
        lines.into_iter().chain(blocks)
    });
    let all: Vec<Case> = passes.chain(goals).chain(through).collect();
    every_sort(&all)
}

/// Runs `case` with the units as `a`, and beside it, tick for tick, as `b`.
/// Every unit must be in the same place in both at every tick.
fn run_beside(sort: Sort, case: Case, a: Stand, b: Stand) {
    let mut first = World::new(sort, case, a, ORIGIN);
    let mut second = World::new(sort, case, b, ORIGIN);
    for tick in 0..case.ticks() {
        first.step();
        second.step();
        let (here, there) = (first.places(), second.places());
        if let Some(k) = (0..here.len()).find(|&k| here[k] != there[k]) {
            panic!(
                "{}: at tick {tick} unit {k} is at {:?} with {a:?} and at {:?} with {b:?}, {} mm \
                 apart",
                sort.name(case),
                here[k],
                there[k],
                dist(here[k], there[k])
            );
        }
    }
}

#[test]
fn a_unit_at_rest_is_to_walkers_of_another_side_what_a_firm_one_is() {
    // And walkers that stall and make way for their own go round the units
    // that stand, which have been at rest longer, as they go round firm ones.
    let cases = cases();
    assert_eq!(cases.len(), 138);
    on_threads(cases, |(sort, case)| {
        run_beside(sort, case, SIDES, Stand::Firm);
    });
}

// ------------------------------------------------------------ the number

#[test]
fn the_number_of_a_side_means_nothing_on_open_ground() {
    let [
        small_slowing,
        small_driving,
        middle_slowing,
        middle_driving,
        large_slowing,
        large_driving,
    ] = sorts()[..]
    else {
        panic!("six sorts");
    };
    let cases = [
        (middle_slowing, Case::Pass { k: 0, replans: 5 }),
        (
            small_driving,
            Case::Line {
                gap: 1,
                round: false,
            },
        ),
        (
            large_slowing,
            Case::Block {
                gap: 1,
                round: true,
            },
        ),
        (
            large_driving,
            Case::Line {
                gap: 1,
                round: true,
            },
        ),
        (small_slowing, Case::GoalTaken { k: 2 }),
        (middle_driving, Case::GoalTaken { k: 2 }),
    ];
    on_threads(cases, |(sort, case)| {
        // Every unit on one side is no unit on a side, and any two numbers
        // that differ are any other two.
        run_beside(sort, case, Stand::Sides(7, 7), Stand::Plain);
        run_beside(sort, case, Stand::Sides(9, 4), SIDES);
    });
}

/// One of the crowds of `random` that cross mazes and are sent again, set up as
/// `cross_random_maps_turning` sets it up, with slowing units, and run as there
/// for 600 ticks: 40 units 1 m across on the 20 by 14 m map of `seed`, with
/// `8 + seed` per cent of its cells blocked, each sent from one cell to
/// another, and sent again up to 5 times when it reports. With `sides`, the
/// units added first, third and so on are on the first and the others on the
/// second.
fn maze(seed: u64, sides: Option<[u16; 2]>) -> Scenario {
    let radius = 500;
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
    let map = Map::random(&mut rng, 20, 14, 8 + seed as usize);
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
        limits: Some(typical_limits()),
        ..Config::default()
    };
    let mut run = Scenario::new(map, mesh, plans, config);
    if let Some(sides) = sides {
        for k in 0..40 {
            assert!(run.crowd.set_side(run.units[k].id, sides[k % 2]));
        }
    }
    let mut sent = [0; 40];
    let mut read = 0;
    for _ in 0..600 {
        run.step();
        let fresh: Vec<Event> = run.events[read..].iter().map(|&(_, event)| event).collect();
        read = run.events.len();
        for event in fresh {
            if let Event::Stalled(id) | Event::NeedsRoute(id) = event {
                let k = run.units.iter().position(|unit| unit.id == id).unwrap();
                if sent[k] < 5 && run.send(k) {
                    sent[k] += 1;
                }
            }
        }
    }
    run
}

#[test]
fn the_number_of_a_side_means_nothing_in_a_crowd_that_crosses_a_maze() {
    let runs = on_threads([None, Some([7, 7]), Some([1, 2]), Some([9, 4])], |sides| {
        maze(1, sides)
    });
    let same = |a: &Scenario, b: &Scenario, what: &str| {
        let differs = a.trace.iter().zip(&b.trace).position(|(a, b)| a != b);
        assert_eq!(differs, None, "{what}: the first tick that differs");
        assert_eq!(a.events, b.events, "{what}");
    };
    same(&runs[0], &runs[1], "every unit on side 7");
    same(&runs[2], &runs[3], "sides 9 and 4 for sides 1 and 2");
    // The two sides matter on this map, so what is compared says something.
    assert!(runs[0].trace != runs[2].trace, "two sides change nothing");
}

// ------------------------------------------------------------ friend and enemy

/// The unit at rest and the walker of `passed`, and the walker's id.
fn met(mesh: &NavMesh) -> (Crowd, AgentId, AgentId) {
    let (crowd, unit) = passed(mesh);
    let walker = crowd.agents().map(|(id, _)| id).find(|&id| id != unit);
    (crowd, unit, walker.expect("two units"))
}

/// `met` with the unit and the walker on the sides given, if any: where each
/// was at the end of each of 600 ticks.
fn run_met(sides: Option<(u16, u16)>) -> Vec<(Point, Point)> {
    let mesh = ground();
    let (mut crowd, unit, walker) = met(&mesh);
    if let Some((of_unit, of_walker)) = sides {
        assert!(crowd.set_side(unit, of_unit));
        assert!(crowd.set_side(walker, of_walker));
    }
    let mut events = Vec::new();
    (0..600)
        .map(|_| {
            crowd.tick(&[&mesh], &mut events);
            (place(&crowd, unit), place(&crowd, walker))
        })
        .collect()
}

#[test]
fn a_unit_at_rest_makes_way_for_a_walker_of_its_own_side_and_for_none_of_another() {
    let plain = run_met(None);
    let friend = run_met(Some((3, 3)));
    let enemy = run_met(Some((3, 4)));
    let furthest = |run: &[(Point, Point)]| run.iter().map(|&(at, _)| dist(at, HOME)).max();
    // Measured: the walker of its own side moves it 1282 mm.
    assert!(furthest(&plain) > Some(1000), "{:?}", furthest(&plain));
    assert_eq!(friend, plain);
    assert_eq!(furthest(&enemy), Some(0));
    let past = enemy[enemy.len() - 1].1;
    assert!(dist(past, p(36_000, 10_000)) <= 100, "{past:?}");
}

#[test]
fn of_two_units_of_two_sides_at_rest_the_one_that_was_there_holds() {
    // The walker's goal is 2 r from the centre of the unit that stands, so it
    // arrives touching it, and from then the two stand to each other. Measured:
    // the small kind stops at exactly 2 r, the town kinds come up to 108 mm
    // inside, and it is those that take the push back out.
    on_threads(sorts(), |sort| {
        let case = Case::GoalTaken { k: 2 };
        let mut world = World::new(sort, case, SIDES, ORIGIN);
        world.run();
        let name = sort.name(case);
        assert_eq!(world.off, 0, "{name}: the unit that was there moved");
        let view = world.crowd.agent(world.walkers[0].id).unwrap();
        assert_eq!(
            (view.status, view.speed),
            (Some(Status::Arrived), 0),
            "{name}"
        );
        let together = 2 * i64::from(sort.limits.radius);
        assert!(
            dist_sq(view.at.point, world.posts[0]) >= together * together,
            "{name}: {} mm from the other's centre",
            dist(view.at.point, world.posts[0])
        );
    });
}

/// Two units 1 m across, `b` 600 mm east of `a` and so 400 mm into it, `b`
/// added `later` ticks after `a`, on `sides`. Says how far each was from where
/// it was added, and how far apart they were, 15 ticks after `b` was added,
/// which is before either goes home.
fn overlapping(sides: (u16, u16), weights: (u16, u16), later: u32) -> (i64, i64, i64) {
    let mesh = ground();
    let mut crowd = Crowd::new(CrowdSettings::default());
    let (from_a, from_b) = (p(20_000, 10_000), p(20_600, 10_000));
    let mut events = Vec::new();
    let a = add(&mut crowd, &mesh, from_a, weights.0);
    assert!(crowd.set_side(a, sides.0));
    for _ in 0..later {
        crowd.tick(&[&mesh], &mut events);
    }
    let b = add(&mut crowd, &mesh, from_b, weights.1);
    assert!(crowd.set_side(b, sides.1));
    for _ in 0..15 {
        crowd.tick(&[&mesh], &mut events);
    }
    let (at_a, at_b) = (place(&crowd, a), place(&crowd, b));
    (dist(at_a, from_a), dist(at_b, from_b), dist(at_a, at_b))
}

#[test]
fn of_two_units_of_two_sides_that_overlap_the_one_longer_at_rest_holds() {
    // At rest as long: they share the push by weight, as units of one side do.
    for weights in [(1, 1), (3, 1)] {
        let two = overlapping((1, 2), weights, 0);
        assert_eq!(two, overlapping((1, 1), weights, 0), "{weights:?}");
        assert!(two.0 > 0 && two.1 > 0 && two.2 >= 999, "{two:?}");
    }
    // One was there first: it takes none of the push from a unit of another
    // side, whatever the weights, where one of its own side moves it by weight.
    for weights in [(1, 1), (1, 100)] {
        let (old, new, apart) = overlapping((1, 2), weights, 10);
        assert_eq!(old, 0, "{weights:?}");
        assert!(new >= 399 && apart >= 999, "{weights:?}: {new}, {apart} mm");
        let (old, ..) = overlapping((1, 1), weights, 10);
        assert!(old > 150, "{weights:?}: {old} mm");
    }
}

// --------------------------------------------------------- what is in view

/// Where the unit of `passed` goes to when it makes way for a walker of its own
/// side with nothing round it: as far from `HOME` as it gets.
const ASIDE: Point = Point::new(20_940, 10_873);

/// What came of `beside`.
struct Beside {
    /// The most that the unit, and the third, were from where they were added.
    unit: i64,
    third: i64,
    /// The most that the two were inside each other at the end of any tick.
    deepest: i64,
}

/// The unit and the walker of `passed`, on side 1, and a third unit, of side 2,
/// at rest at `ASIDE` and told to stand firm if `firm`, for 600 ticks. The
/// third has been at rest `longer` ticks longer than the unit: that many less,
/// below 0.
fn beside(longer: i32, firm: bool) -> Beside {
    let mesh = ground();
    let mut crowd = Crowd::new(CrowdSettings::default());
    let mut events = Vec::new();
    let add_third = |crowd: &mut Crowd| {
        let third = add(crowd, &mesh, ASIDE, 1);
        assert!(crowd.set_side(third, 2));
        assert!(crowd.set_firm(third, firm));
        third
    };
    let early = (longer > 0).then(|| add_third(&mut crowd));
    for _ in 0..longer {
        crowd.tick(&[&mesh], &mut events);
    }
    let unit = add(&mut crowd, &mesh, HOME, 1);
    assert!(crowd.set_side(unit, 1));
    for _ in longer..0 {
        crowd.tick(&[&mesh], &mut events);
    }
    let third = early.unwrap_or_else(|| add_third(&mut crowd));
    let walker = add(&mut crowd, &mesh, p(6000, 10_000), 1);
    assert!(crowd.set_side(walker, 1));
    send(&mut crowd, &mesh, walker, p(36_000, 10_000));
    let mut run = Beside {
        unit: 0,
        third: 0,
        deepest: 0,
    };
    for _ in 0..600 {
        crowd.tick(&[&mesh], &mut events);
        let (at, there) = (place(&crowd, unit), place(&crowd, third));
        run.unit = run.unit.max(dist(at, HOME));
        run.third = run.third.max(dist(there, ASIDE));
        run.deepest = run.deepest.max(1000 - dist(at, there));
    }
    run
}

#[test]
fn a_unit_making_way_goes_round_one_of_another_side_that_will_not_move_for_it() {
    // One that has been at rest longer, by one tick, and one that stands firm,
    // though it has been at rest for less. Measured with both left out, as
    // other units of other sides are: the unit steps 95 mm into the first; and
    // 32 mm into the second, which also pushes that one 474 mm from its place,
    // as the unit has been at rest longer.
    for (longer, firm) in [(1, false), (-10, true)] {
        let run = beside(longer, firm);
        assert_eq!((run.third, run.deepest), (0, 0), "{longer}, {firm}");
        // It did make way.
        assert!(run.unit > 1000, "{longer}, {firm}: {} mm", run.unit);
    }
}

#[test]
fn two_units_of_two_sides_at_rest_as_long_keep_neither_in_view() {
    // The unit that makes way steps into the other as if it were not there, and
    // separation shares the push: measured 32 mm deep, and the other 455 mm
    // from its place.
    let run = beside(0, false);
    assert!(run.deepest > 0, "{} mm", run.deepest);
    assert!(run.third > 100, "{} mm", run.third);
}

#[test]
fn a_unit_that_came_to_rest_after_one_that_steps_aside_is_moved_by_it() {
    // The unit makes way for its own side toward a third that has been at rest
    // for less, and does not turn out for it. It is the third that keeps the
    // unit in view and gets out of its way: measured, as far as 1375 mm from
    // its place, without the two touching.
    let run = beside(-10, false);
    assert!(run.third > 1000, "{} mm", run.third);
    assert_eq!(run.deepest, 0);
}

/// Six places round `HOME`, 1400 to 1600 mm from it: as many as the neighbours
/// that a unit looks at, and nearer than a walker that comes at it from afar.
const RING: [(Coord, Coord); 6] = [
    (800, 1386),
    (-800, 1386),
    (0, 1600),
    (800, -1386),
    (-800, -1386),
    (0, -1600),
];

/// The unit and the walker of `passed`, on side 1, and a unit of side 2 at each
/// place of `RING`, told to stand firm if `firm`, for 600 ticks. Those six have
/// been at rest `longer` ticks longer than the unit, or for that many less,
/// below 0. With `sent` they are on their way instead, at 20 mm a second.
/// Returns how far the unit was from `HOME` at the most, and whether all six
/// were on their way on the tick that it first moved.
fn ringed(longer: i32, firm: bool, sent: bool) -> (i64, bool) {
    let mesh = ground();
    let mut crowd = Crowd::new(CrowdSettings::default());
    let mut events = Vec::new();
    let add_ring = |crowd: &mut Crowd| {
        RING.map(|(dx, dy)| {
            let at = p(HOME.x + dx, HOME.y + dy);
            let mut limits = typical_limits();
            if sent {
                limits = Kinematics::per_second(500, 20, 5_000, 10_000, 6_000, 20);
            }
            let spec = AgentSpec {
                layer: 0,
                limits,
                weight: 1,
            };
            let other = crowd.add(spec, standing(&mesh, at), Angle::ZERO);
            assert!(crowd.set_side(other, 2));
            assert!(crowd.set_firm(other, firm));
            if sent {
                send(crowd, &mesh, other, p(at.x + 8000, at.y));
            }
            other
        })
    };
    let early = (longer > 0).then(|| add_ring(&mut crowd));
    for _ in 0..longer {
        crowd.tick(&[&mesh], &mut events);
    }
    let unit = add(&mut crowd, &mesh, HOME, 1);
    assert!(crowd.set_side(unit, 1));
    for _ in longer..0 {
        crowd.tick(&[&mesh], &mut events);
    }
    let ring = early.unwrap_or_else(|| add_ring(&mut crowd));
    let walker = add(&mut crowd, &mesh, p(6000, 10_000), 1);
    assert!(crowd.set_side(walker, 1));
    send(&mut crowd, &mesh, walker, p(36_000, 10_000));
    let (mut furthest, mut under_way) = (0, false);
    for _ in 0..600 {
        crowd.tick(&[&mesh], &mut events);
        let off = dist(place(&crowd, unit), HOME);
        if furthest == 0 && off > 0 {
            under_way = ring
                .iter()
                .all(|&other| crowd.agent(other).unwrap().status == Some(Status::Moving));
        }
        furthest = furthest.max(off);
    }
    (furthest, under_way)
}

#[test]
fn units_of_other_sides_that_are_left_out_use_up_none_of_the_neighbours() {
    // At rest as long as the unit, at rest for less, and on their way: it
    // leaves them out before it picks its nearest, so it sees the walker of its
    // own side and makes way. Measured: 757, 809 and 208 mm. Picked first and
    // then left out, they would hide the walker, and it would not move.
    for (longer, sent) in [(0, false), (-10, false), (0, true)] {
        let (moved, under_way) = ringed(longer, false, sent);
        assert!(moved > 100, "{longer}, {sent}: {moved} mm");
        assert_eq!(under_way, sent);
    }
}

#[test]
fn units_of_other_sides_that_are_kept_in_view_are_neighbours_like_any_other() {
    // Six that have been at rest longer, by one tick, or that stand firm are
    // its six nearest, and it does not see the walker that comes: it stays
    // where it is, where with none round it it makes way by 1282 mm.
    for (longer, firm) in [(1, false), (-10, true)] {
        assert_eq!(ringed(longer, firm, false).0, 0, "{longer}, {firm}");
    }
}

// ----------------------------------------------------- with firm, and changing

#[test]
fn a_firm_unit_does_not_move_for_a_walker_of_its_own_side() {
    let mesh = ground();
    let (mut crowd, unit, walker) = met(&mesh);
    assert!(crowd.set_side(unit, 3));
    assert!(crowd.set_side(walker, 3));
    assert!(crowd.set_firm(unit, true));
    let mut events = Vec::new();
    for tick in 0..600 {
        crowd.tick(&[&mesh], &mut events);
        assert_eq!(place(&crowd, unit), HOME, "tick {tick}");
    }
    let past = place(&crowd, walker);
    assert!(dist(past, p(36_000, 10_000)) <= 100, "{past:?}");
}

#[test]
fn a_unit_whose_side_is_changed_at_rest_holds_from_the_next_tick() {
    // The run of a unit and a walker of one side, up to the last tick before
    // the unit starts to make way.
    let friend = run_met(Some((3, 3)));
    let goes = friend
        .iter()
        .position(|&(at, _)| at != HOME)
        .expect("it gives way");
    let mesh = ground();
    let (mut crowd, unit, walker) = met(&mesh);
    assert!(crowd.set_side(unit, 3));
    assert!(crowd.set_side(walker, 3));
    let mut events = Vec::new();
    for &(at, there) in &friend[..goes] {
        crowd.tick(&[&mesh], &mut events);
        assert_eq!((place(&crowd, unit), place(&crowd, walker)), (at, there));
    }
    // The walker is near, and was about to make it move.
    let apart = dist(place(&crowd, walker), HOME);
    assert!(apart < 8000, "{apart} mm");
    assert!(crowd.set_side(unit, 4));
    for tick in goes..600 {
        crowd.tick(&[&mesh], &mut events);
        assert_eq!(place(&crowd, unit), HOME, "tick {tick}");
    }
    let past = place(&crowd, walker);
    assert!(dist(past, p(36_000, 10_000)) <= 100, "{past:?}");
}

#[test]
fn a_unit_is_on_side_0_until_it_is_told_and_only_a_unit_in_the_crowd_has_a_side() {
    let mesh = ground();
    let mut crowd = Crowd::new(CrowdSettings::default());
    let unit = add(&mut crowd, &mesh, p(10_000, 10_000), 1);
    assert_eq!(crowd.side(unit), Some(0));
    assert!(crowd.set_side(unit, u16::MAX));
    assert_eq!(crowd.side(unit), Some(u16::MAX));
    // It stays set whatever else the game does with the unit.
    send(&mut crowd, &mesh, unit, p(20_000, 10_000));
    assert!(crowd.stop(unit));
    assert!(crowd.place(unit, standing(&mesh, p(30_000, 4000))));
    assert_eq!(crowd.side(unit), Some(u16::MAX));
    assert!(crowd.set_side(unit, 7));
    assert_eq!(crowd.side(unit), Some(7));
    assert!(crowd.remove(unit));
    assert!(!crowd.set_side(unit, 7));
    assert_eq!(crowd.side(unit), None);
}

// ------------------------------------------------------------ two armies

/// Where each unit of an army starts, and its route if there is one.
type Army = Vec<(Location, Option<Path>)>;

/// The mesh of `examples/timing.rs` as it is when its two armies of 250 are
/// made, the two, one after the other, and the state of its generator then.
/// What that program does before them that draws from the generator, or changes
/// the mesh, is here in its order, without the timing.
fn timing_armies() -> (NavMesh, Army, u64) {
    const COLS: usize = 64;
    const ROWS: usize = 52;
    const CELL: i32 = 4000;

    let mut rng = Rng(0x9E37_79B9_7F4A_7C15);
    let vertices: Vec<Point> = (0..(COLS + 1) * (ROWS + 1))
        .map(|i| {
            p(
                (i % (COLS + 1)) as i32 * CELL,
                (i / (COLS + 1)) as i32 * CELL,
            )
        })
        .collect();
    let corner = |x: usize, y: usize| (y * (COLS + 1) + x) as u32;
    let mut polygons = Vec::new();
    for y in 0..ROWS {
        for x in 0..COLS {
            if rng.below(5) != 0 {
                polygons.push([
                    corner(x, y),
                    corner(x + 1, y),
                    corner(x + 1, y + 1),
                    corner(x, y + 1),
                ]);
            }
        }
    }
    let mut mesh = NavMesh::from_polygons(&vertices, &polygons).unwrap();

    let anywhere = |rng: &mut Rng| {
        p(
            rng.below(COLS * CELL as usize) as i32,
            rng.below(ROWS * CELL as usize) as i32,
        )
    };
    let skip = |rng: &mut Rng, draws: usize| {
        for _ in 0..draws {
            rng.below(1);
        }
    };
    // 4000 far and 4000 near routes, four draws each.
    skip(&mut rng, 32_000);
    let shapes: Vec<[Point; 4]> = (0..600)
        .map(|_| {
            let at = anywhere(&mut rng);
            let (w, h) = (500 + rng.below(3000) as i32, 500 + rng.below(3000) as i32);
            [
                at,
                p(at.x + w, at.y),
                p(at.x + w, at.y + h),
                p(at.x, at.y + h),
            ]
        })
        .collect();
    let mut edit = mesh.edit_obstacles();
    for shape in &shapes {
        edit.add(shape, ObstacleKind::Blocked).unwrap();
    }
    drop(edit);
    // One obstacle on and off again, five times round 200 of them.
    for _ in 0..5 {
        for shape in shapes.iter().take(200) {
            let moved = shape.map(|q| p(q.x + 1700, q.y + 900));
            let id = mesh.add_obstacle(&moved, ObstacleKind::Avoid).unwrap();
            mesh.remove_obstacle(id);
        }
    }
    // The terrain of generation, and 4000 far and 4000 near routes over it.
    skip(&mut rng, 700 * 4 + 32_000);
    let spots: Vec<Location> = (0..4000)
        .map(|_| {
            loop {
                if let Some(at) = mesh.nearest(anywhere(&mut rng), 0) {
                    break at;
                }
            }
        })
        .collect();
    // The lines of the moves and of the casts, one from each spot.
    for (least, most) in [(100_i64, 1000_i64), (1000, 20_000)] {
        for _ in &spots {
            loop {
                let mut step = || rng.below(2 * most as usize + 1) as i64 - most;
                let (dx, dy) = (step(), step());
                let squared = dx * dx + dy * dy;
                if squared >= least * least && squared <= most * most {
                    break;
                }
            }
        }
    }
    // The thousand movers, each with a heading.
    let mut movers = 0;
    while movers < 1000 {
        let (from, to) = (spots[rng.below(spots.len())], spots[rng.below(spots.len())]);
        if mesh.find_path_between(from, to).is_some() {
            skip(&mut rng, 1);
            movers += 1;
        }
    }

    let width = COLS as i32 * CELL;
    let spot_between = |rng: &mut Rng, left: i32, right: i32| -> Location {
        loop {
            let at = p(
                left + rng.below((right - left) as usize) as i32,
                rng.below(ROWS * CELL as usize) as i32,
            );
            if let Some(there) = mesh.nearest(at, 0) {
                break there;
            }
        }
    };
    let fifth = width / 5;
    let mut army = Army::new();
    for (from, to) in [
        ((0, fifth), (4 * fifth, width)),
        ((4 * fifth, width), (0, fifth)),
    ] {
        for _ in 0..250 {
            let start = spot_between(&mut rng, from.0, from.1);
            let goal = spot_between(&mut rng, to.0, to.1);
            army.push((start, mesh.find_path_between(start, goal)));
        }
    }
    let state = rng.0;
    (mesh, army, state)
}

/// What came of the two armies.
struct Crossed {
    /// Where every unit was at the end of each tick, and the events of it.
    ticks: Vec<(Vec<Point>, Vec<Event>)>,
    arrived: usize,
    new_routes: usize,
}

/// The two armies crossing for 1200 ticks, as `crowd_run` of the timing example
/// runs them, with its new routes for units that report. With `sides`, the
/// first army is on side 1 and the second on side 2.
fn cross_armies(mesh: &NavMesh, army: &Army, state: u64, sides: bool) -> Crossed {
    let mut rng = Rng(state);
    let spec = AgentSpec {
        layer: 0,
        limits: typical_limits(),
        weight: 1,
    };
    let mut crowd = Crowd::new(CrowdSettings::default());
    for (k, (at, path)) in army.iter().enumerate() {
        let heading = Angle(rng.below(1 << 32) as u32);
        let id = crowd.add(spec, *at, heading);
        if sides {
            assert!(crowd.set_side(id, if k < 250 { 1 } else { 2 }));
        }
        if let Some(path) = path {
            assert!(crowd.set_route(id, Follow::new(path.clone())));
        }
    }
    let mut crossed = Crossed {
        ticks: Vec::new(),
        arrived: 0,
        new_routes: 0,
    };
    let mut tries = vec![0_u8; army.len()];
    let mut events = Vec::new();
    for _ in 0..1200 {
        crowd.tick(&[mesh], &mut events);
        for &event in &events {
            let id = match event {
                Event::Arrived(_) => {
                    crossed.arrived += 1;
                    continue;
                }
                Event::Stalled(id) | Event::NeedsRoute(id) => id,
                Event::Corner { .. } | Event::GroupArrived(_) => continue,
            };
            // Up to five new routes, from where the unit is to the end of the
            // route it was first given.
            let k = id.index() as usize;
            let goal = army[k].1.as_ref().and_then(|path| {
                Some(Location {
                    poly: *path.corridor.last()?,
                    point: *path.points.last()?,
                })
            });
            let Some(goal) = goal else {
                continue;
            };
            if tries[k] >= 5 {
                continue;
            }
            tries[k] += 1;
            let here = crowd.agent(id).expect("the unit is in the crowd").at;
            if let Some(path) = mesh.find_path_between(here, goal) {
                assert!(crowd.set_route(id, Follow::new(path)));
                crossed.new_routes += 1;
            }
        }
        let places = crowd.agents().map(|(_, view)| view.at.point).collect();
        crossed.ticks.push((places, events.clone()));
    }
    crossed
}

#[test]
fn two_armies_on_their_way_cross_on_two_sides_as_they_do_on_one() {
    let (mesh, army, state) = timing_armies();
    let runs = on_threads([false, true], |sides| {
        cross_armies(&mesh, &army, state, sides)
    });
    let (one, two) = (&runs[0], &runs[1]);
    let differs = one.ticks.iter().zip(&two.ticks).position(|(a, b)| a != b);
    assert_eq!(differs, None, "the first tick that differs");
    // Measured, and the timing example's own count of arrivals.
    for run in &runs {
        assert_eq!((run.arrived, run.new_routes), (271, 361));
    }
}

// ------------------------------------------------------------ same twice

#[test]
fn sides_leave_a_run_the_same_twice_and_on_ground_that_is_moved() {
    let offset = p(-123_457, 98_761);
    let [
        small_slowing,
        small_driving,
        middle_slowing,
        _,
        large_slowing,
        large_driving,
    ] = sorts()[..]
    else {
        panic!("six sorts");
    };
    let cases = [
        (middle_slowing, Case::Pass { k: 0, replans: 5 }),
        (
            small_driving,
            Case::Line {
                gap: 1,
                round: false,
            },
        ),
        (
            large_slowing,
            Case::Block {
                gap: 1,
                round: true,
            },
        ),
        (
            large_driving,
            Case::Line {
                gap: 1,
                round: true,
            },
        ),
        (small_slowing, Case::GoalTaken { k: 2 }),
    ];
    on_threads(cases, |(sort, case)| {
        let run = |origin: Point| {
            let mut world = World::new(sort, case, SIDES, origin);
            (0..case.ticks())
                .map(|_| {
                    world.step();
                    world.places()
                })
                .collect::<Vec<_>>()
        };
        let first = run(ORIGIN);
        let differs = |other: &[Vec<Point>]| first.iter().zip(other).position(|(a, b)| a != b);
        assert_eq!(differs(&run(ORIGIN)), None, "{}: twice", sort.name(case));
        let back: Vec<Vec<Point>> = run(offset)
            .iter()
            .map(|places| {
                places
                    .iter()
                    .map(|q| p(q.x - offset.x, q.y - offset.y))
                    .collect()
            })
            .collect();
        assert_eq!(differs(&back), None, "{}: moved", sort.name(case));
    });
}
