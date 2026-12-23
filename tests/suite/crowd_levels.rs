//! Crowds on two levels: units on a deck and units on the road under it do not
//! steer round each other, push each other, hold each other up or get each
//! other's walls, and a unit at home, or in a group, keeps its level.
//!
//! The scenes are the flyover (a road, and a deck that crosses over it), the
//! platform (a plaza with a platform over part of it, and a ramp up to it) and,
//! for groups, block maps of two storeys. A unit is compared with the same unit
//! in a run where the units of the other level stand far away at rest, with
//! every unit added in the same order, so that it has the same id in both: an
//! id sets when a unit fetches its walls again. "Far away" is more than the
//! 8 m of the neighbours' reach on the plan.
//!
//! Where a test shows what the crowd does on a mesh built without heights
//! (`without_heights`, the same polygons and links), it is to show that the
//! scene is one where the two levels do get in each other's way.

use super::support::*;

fn on(poly: u32, point: Point) -> Location {
    Location {
        poly: PolyId(poly),
        point,
    }
}

/// The unit of every run here: 2 m across, 5 m/s, at 20 ticks a second.
fn limits() -> Kinematics {
    Kinematics::per_second(1000, 5_000, 5_000, 10_000, 6_000, 20)
}

fn spec() -> AgentSpec {
    AgentSpec {
        layer: 0,
        limits: limits(),
        weight: 1,
    }
}

/// A unit of a run: where it starts, and where it goes, if it goes.
#[derive(Clone, Copy, Debug)]
struct Unit {
    start: Location,
    goal: Option<Location>,
}

fn walks(start: Location, goal: Location) -> Unit {
    Unit {
        start,
        goal: Some(goal),
    }
}

fn stands(at: Location) -> Unit {
    Unit {
        start: at,
        goal: None,
    }
}

/// What a unit was doing at the end of a tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Seen {
    at: Location,
    velocity: Velocity,
    heading: Angle,
}

/// What a crowd did: what each unit was doing after each tick, `trace[tick][unit]`,
/// and the tick on which each unit first said it had arrived, if it did.
struct Run {
    trace: Vec<Vec<Seen>>,
    arrived: Vec<Option<usize>>,
}

impl Run {
    /// The places of unit `unit` on every tick.
    fn places(&self, unit: usize) -> Vec<Location> {
        self.trace.iter().map(|tick| tick[unit].at).collect()
    }

    /// The most, in millimetres, by which `unit` of this run is from `unit` of
    /// `other` on the plan, on any tick.
    fn off(&self, other: &Run, unit: usize) -> i64 {
        self.trace
            .iter()
            .zip(&other.trace)
            .map(|(a, b)| dist(a[unit].at.point, b[unit].at.point))
            .max()
            .unwrap_or(0)
    }

    /// The least distance on the plan, in millimetres, between two units.
    fn closest(&self, a: usize, b: usize) -> i64 {
        self.trace
            .iter()
            .map(|tick| dist(tick[a].at.point, tick[b].at.point))
            .min()
            .unwrap()
    }

    /// How many of `units` arrived.
    fn arrivals(&self, units: std::ops::Range<usize>) -> usize {
        units.filter(|&unit| self.arrived[unit].is_some()).count()
    }
}

/// Puts `units` in a crowd, in order, so that unit `k` has the `k`th id, gives
/// each that has a goal its route, and runs it `ticks` ticks.
fn run_with(mesh: &NavMesh, settings: CrowdSettings, units: &[Unit], ticks: usize) -> Run {
    let mut crowd = Crowd::new(settings);
    let mut ids = Vec::new();
    for unit in units {
        let id = crowd.add(spec(), unit.start, Angle::ZERO);
        if let Some(goal) = unit.goal {
            let path = mesh
                .find_path_between(unit.start, goal)
                .unwrap_or_else(|| panic!("no route from {:?} to {goal:?}", unit.start));
            assert!(crowd.set_route(id, Follow::new(path)));
        }
        ids.push(id);
    }
    let mut events = Vec::new();
    let mut trace = Vec::new();
    let mut arrived = vec![None; units.len()];
    for tick in 0..ticks {
        crowd.tick(&[mesh], &mut events);
        for event in &events {
            if let Event::Arrived(id) = event {
                let unit = ids.iter().position(|other| other == id).unwrap();
                arrived[unit].get_or_insert(tick);
            }
        }
        trace.push(
            ids.iter()
                .map(|&id| {
                    let view = crowd.agent(id).unwrap();
                    Seen {
                        at: view.at,
                        velocity: view.velocity,
                        heading: view.heading,
                    }
                })
                .collect(),
        );
    }
    Run { trace, arrived }
}

fn run(mesh: &NavMesh, units: &[Unit], ticks: usize) -> Run {
    run_with(mesh, CrowdSettings::default(), units, ticks)
}

/// The polygons, vertices and links of `mesh`, with its heights.
#[allow(clippy::type_complexity)]
fn as_built(mesh: &NavMesh) -> (Vec<Point>, Vec<Coord>, Vec<Vec<u32>>, Vec<Vec<Option<u32>>>) {
    let (mut vertices, mut heights, mut polygons, mut links) =
        (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for k in 0..mesh.polygon_count() as u32 {
        let first = vertices.len() as u32;
        vertices.extend(mesh.corners(PolyId(k)));
        heights.extend(mesh.corner_heights(PolyId(k)));
        polygons.push((first..vertices.len() as u32).collect());
        links.push(
            mesh.neighbors(PolyId(k))
                .map(|across| across.map(|poly| poly.0))
                .collect(),
        );
    }
    (vertices, heights, polygons, links)
}

/// The mesh again with the polygons and links it has, and no heights.
fn without_heights(mesh: &NavMesh) -> NavMesh {
    let (vertices, _, polygons, links) = as_built(mesh);
    NavMesh::from_linked_polygons(&vertices, &polygons, &links).unwrap()
}

/// Whether unit `a` of `run` did on every tick what unit `b` of `other` did:
/// the same place, velocity and heading.
fn same_run(run: &Run, a: usize, other: &Run, b: usize) -> bool {
    run.trace.len() == other.trace.len()
        && run
            .trace
            .iter()
            .zip(&other.trace)
            .all(|(x, y)| x[a] == y[b])
}

// ------------------------------------------------------------ the flyover
//
// A road along x at height 0, and a deck 20 m over it along y, that crosses it
// at x 27 to 33 m: polygon 1 is the road under the deck, and polygon 8 the
// deck's span, which runs from y -30 m to 30 m. A ramp at the east end joins
// the deck to the road.

/// The road west of the deck.
const ROAD_WEST: u32 = 0;
/// The road east of the deck.
const ROAD_END: u32 = 2;
/// The deck's span, over the road.
const DECK: u32 = 8;

/// A unit on the road going east under the deck, and a unit on the deck going
/// north over the road.
fn crossing() -> (Unit, Unit) {
    (
        walks(
            on(ROAD_WEST, p(3 * M, 3 * M)),
            on(ROAD_END, p(50 * M, 3 * M)),
        ),
        walks(on(DECK, p(30 * M, -24 * M)), on(DECK, p(30 * M, 25 * M))),
    )
}

/// Where a unit stands at rest on the deck, far from the road.
fn on_the_deck_far_away() -> Unit {
    stands(on(DECK, p(30 * M, -28 * M)))
}

/// Where a unit stands at rest on the road at the start of the road unit's walk.
fn on_the_road_at_the_start() -> Unit {
    stands(on(ROAD_WEST, p(3 * M, 3 * M)))
}

/// Two units cross, one under the other, and each goes as it does alone: the
/// road unit's place, velocity and heading and the deck unit's are the same on
/// every tick as in a run with the other standing far off, and they arrive on
/// the same ticks.
#[test]
fn crossing_units_do_not_see_each_other() {
    let mesh = flyover();
    let (road, deck) = crossing();
    let road_alone = run(&mesh, &[road, on_the_deck_far_away()], 400);
    let deck_alone = run(&mesh, &[on_the_road_at_the_start(), deck], 400);
    let both = run(&mesh, &[road, deck], 400);
    assert!(same_run(&both, 0, &road_alone, 0));
    assert!(same_run(&both, 1, &deck_alone, 1));
    assert_eq!(both.arrived[0], road_alone.arrived[0]);
    assert_eq!(both.arrived[1], deck_alone.arrived[1]);
    assert!(both.arrived[0].is_some() && both.arrived[1].is_some());
    // They did cross: the two were within 3 m of each other on the plan (0.16 m
    // at the least).
    assert!(
        both.closest(0, 1) < 3 * i64::from(M),
        "{}",
        both.closest(0, 1)
    );
}

/// The same two units on the same flyover built without heights are on one
/// level for the crowd, and steer round each other: the road unit goes up to
/// 4.3 m off the way it goes alone, and the deck unit up to 2.6 m, and they
/// arrive 17 and 10 ticks late.
#[test]
fn the_same_units_on_a_mesh_with_no_heights_steer_round_each_other() {
    let mesh = without_heights(&flyover());
    assert!(!mesh.has_heights());
    let (road, deck) = crossing();
    let road_alone = run(&mesh, &[road, on_the_deck_far_away()], 400);
    let deck_alone = run(&mesh, &[on_the_road_at_the_start(), deck], 400);
    let both = run(&mesh, &[road, deck], 400);
    let (road_off, deck_off) = (both.off(&road_alone, 0), both.off(&deck_alone, 1));
    assert!(road_off > i64::from(M), "{road_off}");
    assert!(deck_off > i64::from(M), "{deck_off}");
    assert_eq!(road_off, 4_332);
    assert_eq!(deck_off, 2_621);
    let late = |together: &Run, alone: &Run, unit: usize| {
        together.arrived[unit].unwrap() - alone.arrived[unit].unwrap()
    };
    assert_eq!(late(&both, &road_alone, 0), 17);
    assert_eq!(late(&both, &deck_alone, 1), 10);
}

/// A unit at rest on the deck is not pushed by a unit that drives under it:
/// it does not move, and the unit that drives goes as it does with the other
/// far away.
#[test]
fn a_parked_unit_is_not_pushed_by_a_unit_under_it() {
    let mesh = flyover();
    let (road, _) = crossing();
    let parked = stands(on(DECK, p(30 * M, 3 * M)));
    let with = run(&mesh, &[road, parked], 300);
    let without = run(&mesh, &[road, on_the_deck_far_away()], 300);
    assert!(same_run(&with, 0, &without, 0));
    assert!(with.places(1).iter().all(|&at| at == parked.start));
    assert!(with.arrived[0].is_some());
    // The road unit did pass right under it.
    assert!(with.closest(0, 1) < i64::from(M), "{}", with.closest(0, 1));
}

/// On a mesh with no heights the same unit is pushed up to 2.2 m.
#[test]
fn on_a_mesh_with_no_heights_a_unit_driving_through_pushes_a_parked_one() {
    let mesh = without_heights(&flyover());
    let (road, _) = crossing();
    let parked = stands(on(DECK, p(30 * M, 3 * M)));
    let with = run(&mesh, &[road, parked], 300);
    let pushed = with
        .places(1)
        .iter()
        .map(|at| dist(at.point, parked.start.point))
        .max()
        .unwrap();
    assert_eq!(pushed, 2_200, "{pushed}");
}

// Two streams: twenty units along the road and twenty along the deck.

/// Units to a stream.
const STREAM: usize = 20;

/// A place on the ground of the flyover at `height`.
fn at_height(mesh: &NavMesh, point: Point, height: Coord) -> Location {
    Location {
        poly: mesh
            .locate_at(point, height)
            .unwrap_or_else(|| panic!("{point:?} is on no ground")),
        point,
    }
}

/// Twenty units on the road in two columns 3 m apart, 2.5 m between units in
/// a column, that set out from the west end for places east of the deck, in
/// the order they stand.
fn road_stream(mesh: &NavMesh) -> Vec<Unit> {
    (0..STREAM as i32)
        .map(|k| {
            let (row, lane) = (k / 2, k % 2);
            let y = 1_500 + 3_000 * lane;
            walks(
                at_height(mesh, p(1_500 + 2_500 * row, y), 0),
                at_height(mesh, p(36_000 + 2_500 * row, y), 0),
            )
        })
        .collect()
}

/// Twenty units on the deck in two columns 3 m apart, 2.5 m between units in
/// a column, that set out from the south end of the deck for places north of the
/// road, in the order they stand.
fn deck_stream(mesh: &NavMesh) -> Vec<Unit> {
    (0..STREAM as i32)
        .map(|k| {
            let (row, lane) = (k / 2, k % 2);
            let x = 28_500 + 3_000 * lane;
            walks(
                at_height(mesh, p(x, -28_500 + 2_500 * row), FLYOVER_DECK),
                at_height(mesh, p(x, 7_000 + 2_500 * row), FLYOVER_DECK),
            )
        })
        .collect()
}

/// `count` units at rest on the road, east of where the deck stream goes: more
/// than 8 m, the neighbours' reach, from the deck stream.
fn standing_on_the_road(mesh: &NavMesh, count: usize) -> Vec<Unit> {
    (0..count as i32)
        .map(|k| {
            let (column, row) = (k % 7, k / 7);
            stands(at_height(
                mesh,
                p(41_000 + 2_500 * column, 500 + 2_500 * row),
                0,
            ))
        })
        .collect()
}

/// `count` units at rest on the deck, north of the road and east of where the
/// deck stream goes: more than 8 m from both streams.
fn standing_on_the_deck(mesh: &NavMesh, count: usize) -> Vec<Unit> {
    (0..count as i32)
        .map(|k| {
            let (column, row) = (k % 7, k / 7);
            stands(at_height(
                mesh,
                p(41_000 + 2_500 * column, 30_500 + 2_500 * row),
                FLYOVER_DECK,
            ))
        })
        .collect()
}

/// The ticks the streams are run. With levels the last unit of either arrives
/// on tick 236, together or alone; on a mesh with no heights the streams hold
/// each other up, and the units that get through do so later than that.
const STREAM_TICKS: usize = 600;

/// The three runs of the streams on `mesh`, which is the flyover or the same
/// polygons with other heights: both together, the road stream with stand-ins
/// on the deck, and the deck stream with stand-ins on the road. Unit `k` of the
/// road stream has id `k` and unit `k` of the deck stream id `20 + k` in all
/// three.
fn streams(mesh: &NavMesh) -> (Run, Run, Run) {
    // The places are those of the flyover with its heights, for any mesh.
    let scene = flyover();
    let (road, deck) = (road_stream(&scene), deck_stream(&scene));
    let together: Vec<Unit> = road.iter().chain(&deck).copied().collect();
    let road_alone: Vec<Unit> = road
        .iter()
        .copied()
        .chain(standing_on_the_deck(&scene, STREAM))
        .collect();
    let deck_alone: Vec<Unit> = standing_on_the_road(&scene, STREAM)
        .into_iter()
        .chain(deck.iter().copied())
        .collect();
    (
        run(mesh, &together, STREAM_TICKS),
        run(mesh, &road_alone, STREAM_TICKS),
        run(mesh, &deck_alone, STREAM_TICKS),
    )
}

/// A stream on the road and a stream on the deck over it cross, and every unit
/// goes as it does with only its own stream on the flyover: 20 of the road
/// stream and 20 of the deck stream arrive, as when each is alone, and every
/// unit is where it is alone on every tick.
#[test]
fn two_streams_on_two_levels_go_as_each_does_alone() {
    let mesh = flyover();
    let (together, road_alone, deck_alone) = streams(&mesh);
    assert_eq!(together.arrivals(0..STREAM), 20);
    assert_eq!(together.arrivals(STREAM..2 * STREAM), 20);
    assert_eq!(road_alone.arrivals(0..STREAM), 20);
    assert_eq!(deck_alone.arrivals(STREAM..2 * STREAM), 20);
    for k in 0..STREAM {
        assert!(same_run(&together, k, &road_alone, k), "road unit {k}");
        assert!(
            same_run(&together, STREAM + k, &deck_alone, STREAM + k),
            "deck unit {}",
            STREAM + k
        );
        assert_eq!(together.arrived[k], road_alone.arrived[k]);
        assert_eq!(together.arrived[STREAM + k], deck_alone.arrived[STREAM + k]);
    }
}

/// With no heights the same streams hold each other up: 14 of the road stream
/// and 10 of the deck stream arrive, where 20 and 20 arrive alone, and no unit
/// goes as it goes alone.
#[test]
fn the_same_streams_on_a_mesh_with_no_heights_hold_each_other_up() {
    let mesh = without_heights(&flyover());
    let (together, road_alone, deck_alone) = streams(&mesh);
    assert_eq!(road_alone.arrivals(0..STREAM), 20);
    assert_eq!(deck_alone.arrivals(STREAM..2 * STREAM), 20);
    assert_eq!(together.arrivals(0..STREAM), 14);
    assert_eq!(together.arrivals(STREAM..2 * STREAM), 10);
    assert!((0..STREAM).all(|k| !same_run(&together, k, &road_alone, k)));
    assert!((STREAM..2 * STREAM).all(|k| !same_run(&together, k, &deck_alone, k)));
}

/// Units added in another order of streams go as the units with the same part
/// do in the run above. The units a crowd keeps are in id order, so the deck
/// stream is here visited before the road stream, and each stream has the ids
/// of its units shifted by a multiple of 16: an id sets the tick on which a
/// unit fetches its walls again, and how far it goes before it does, by its
/// value modulo 16 and modulo 4, so units are compared by ids that agree
/// modulo 16. The ids not used by the streams are stand-ins at rest, far from
/// both.
#[test]
fn units_added_in_another_order_go_as_they_do_in_the_first() {
    let mesh = flyover();
    let (together, _, _) = streams(&mesh);
    let (road, deck) = (road_stream(&mesh), deck_stream(&mesh));
    let stand = standing_on_the_deck(&mesh, 12);
    // Ids 0 to 3 stand, the deck stream has 4 to 23 (20 + k less 16), 24 to 31
    // stand, and the road stream has 32 to 51 (k plus 32).
    let reordered: Vec<Unit> = stand[..4]
        .iter()
        .chain(&deck)
        .chain(&stand[4..])
        .chain(&road)
        .copied()
        .collect();
    assert_eq!(reordered.len(), 52);
    let other = run(&mesh, &reordered, STREAM_TICKS);
    for k in 0..STREAM {
        assert!(
            same_run(&other, 4 + k, &together, STREAM + k),
            "deck unit {k}"
        );
        assert!(same_run(&other, 32 + k, &together, k), "road unit {k}");
        assert_eq!(other.arrived[4 + k], together.arrived[STREAM + k]);
        assert_eq!(other.arrived[32 + k], together.arrived[k]);
    }
    assert_eq!(other.arrivals(4..24), 20);
    assert_eq!(other.arrivals(32..52), 20);
}

/// A mesh whose every vertex has height 0 is one level, so a crowd on it does
/// what the same crowd does on the same mesh with no heights: the two streams
/// of the flyover, 14 and 10 of which arrive, are the same on every tick.
#[test]
fn a_mesh_with_every_height_0_gives_the_crowd_of_a_mesh_with_no_heights() {
    let mesh = flyover();
    let (vertices, heights, polygons, links) = as_built(&mesh);
    let level = NavMesh::from_linked_polygons_with_heights(
        &vertices,
        &vec![0; heights.len()],
        &polygons,
        &links,
    )
    .unwrap();
    assert!(level.has_heights() && !without_heights(&mesh).has_heights());
    let (with, _, _) = streams(&level);
    let (without, _, _) = streams(&without_heights(&mesh));
    assert_eq!(with.trace, without.trace);
    assert_eq!(with.arrived, without.arrived);
    assert_eq!(with.arrivals(0..STREAM), 14);
    assert_eq!(with.arrivals(STREAM..2 * STREAM), 10);
}

// A unit waiting for home, and a unit held up.

/// The tick on which unit 0 of `run` is back within 300 mm of `home`, after it
/// was pushed off by more than a metre; and the tick on which it was pushed.
fn pushed_and_back(run: &Run, home: Point) -> (usize, usize) {
    let away = run
        .trace
        .iter()
        .position(|tick| dist(tick[0].at.point, home) > 1_000)
        .expect("it was pushed off");
    let back = (away..run.trace.len())
        .find(|&tick| dist(run.trace[tick][0].at.point, home) <= 300)
        .expect("it went back");
    (away, back)
}

/// A unit at rest on the road under the deck is pushed off its place by a
/// walker, and waits to go back till no unit on its way has been within 4 m of
/// it for 20 ticks. A unit that walks over it, on the deck, within 4 m of it on
/// the plan from tick 109 to tick 138 of the run, does not keep it waiting: it
/// is back on the tick it is back with the deck unit standing far off.
#[test]
fn a_unit_waiting_to_go_home_is_not_kept_waiting_by_units_over_it() {
    let mesh = flyover();
    let home = p(30 * M, 3 * M);
    let waiting = stands(on(1, home));
    let walker = walks(on(0, p(12 * M, 3 * M)), on(2, p(50 * M, 3 * M)));
    let over = walks(on(DECK, p(30 * M, -24 * M)), on(DECK, p(30 * M, 25 * M)));
    let alone = run(&mesh, &[waiting, walker, on_the_deck_far_away()], 400);
    let passing = run(&mesh, &[waiting, walker, over], 400);
    assert_eq!(pushed_and_back(&alone, home), (69, 151));
    assert_eq!(pushed_and_back(&passing, home), (69, 151));
    assert!(same_run(&passing, 0, &alone, 0));
    // The deck unit was over it, within 4 m on the plan, from tick 109.
    let near: Vec<usize> = (0..400)
        .filter(|&tick| {
            dist(
                passing.trace[tick][0].at.point,
                passing.trace[tick][2].at.point,
            ) < 4 * M as i64
        })
        .collect();
    assert_eq!((near[0], *near.last().unwrap()), (109, 138));
}

/// On a mesh with no heights the same deck unit is traffic, and the unit is
/// back 52 ticks later.
#[test]
fn on_a_mesh_with_no_heights_a_unit_over_it_keeps_a_waiting_unit_waiting() {
    let mesh = without_heights(&flyover());
    let home = p(30 * M, 3 * M);
    let waiting = stands(on(1, home));
    let walker = walks(on(0, p(12 * M, 3 * M)), on(2, p(50 * M, 3 * M)));
    let over = walks(on(DECK, p(30 * M, -24 * M)), on(DECK, p(30 * M, 25 * M)));
    let alone = run(&mesh, &[waiting, walker, on_the_deck_far_away()], 400);
    let passing = run(&mesh, &[waiting, walker, over], 400);
    assert_eq!(pushed_and_back(&alone, home), (69, 151));
    assert_eq!(pushed_and_back(&passing, home), (69, 203));
}

/// A unit that arrived on the deck has its place for its home. `place` puts it
/// on the road right under that, and the place it is put at is its home, so it
/// is at home and stays. (That a unit that is under its home by another way
/// than `place` is away from home, and does not go there, can be seen only in
/// the crowd's own state: see the unit tests of the crowd.)
#[test]
fn a_unit_placed_on_the_road_under_its_old_home_has_a_new_home_there() {
    let mesh = flyover();
    let mut crowd = Crowd::new(CrowdSettings::default());
    let start = on(DECK, p(30 * M, -2 * M));
    let up_there = on(DECK, p(30 * M, 3 * M));
    let id = crowd.add(spec(), start, Angle::ZERO);
    let path = mesh.find_path_between(start, up_there).unwrap();
    assert!(crowd.set_route(id, Follow::new(path)));
    assert_eq!(crowd.home(id), None);
    let mut events = Vec::new();
    for _ in 0..100 {
        crowd.tick(&[&mesh], &mut events);
    }
    assert_eq!(crowd.agent(id).unwrap().status, Some(Status::Arrived));
    assert_eq!(crowd.home(id), Some(up_there.point));
    let under = on(1, up_there.point);
    assert!(crowd.place(id, under));
    assert_eq!(crowd.home(id), Some(up_there.point));
    for _ in 0..100 {
        crowd.tick(&[&mesh], &mut events);
        let unit = crowd.agent(id).unwrap();
        assert_eq!(unit.at, under);
        assert_eq!(unit.velocity, Velocity::ZERO);
    }
}

// The platform

/// The plaza under the platform, and a unit on it at (17 m, 10 m): the walls
/// the public list gives it are by the plan.
#[test]
fn the_public_wall_lists_judge_by_the_plan() {
    let mesh = platform();
    let unit = on(3, p(17 * M, 10 * M));
    let walls = mesh.walls_near(unit, 8 * M);
    let sides = [
        (p(10 * M, 9 * M), p(20 * M, 9 * M)),
        (p(20 * M, 11 * M), p(10 * M, 11 * M)),
    ];
    for side in sides {
        assert!(walls.contains(&side), "{side:?} in {walls:?}");
    }
    assert_eq!(walls.len(), 11, "{walls:?}");
    let mut into = Vec::new();
    mesh.walls_near_into(unit, 8 * M, &mut into);
    assert_eq!(into, walls);
    // The sides are 1 m from the unit on the plan, and the ramp is 4.2 m over
    // the unit there.
    assert_eq!(dist(unit.point, p(17 * M, 9 * M)), 1_000);
    assert_eq!(mesh.height_at(on(4, p(17 * M, 9 * M))), 4_200);
    assert_eq!(mesh.height_at(unit), 0);
}

/// The two units of the platform scene: one walks east along the platform from
/// (22 m, 10 m) to (36 m, 10 m), the other west along the plaza under it from
/// (36 m, 10 m) to (22 m, 10 m). The platform is 6 m up, so, with a gap of 2 m,
/// they are on different levels only within 4 m of each other on the plan.
fn over_and_under() -> (Unit, Unit) {
    (
        walks(on(5, p(22 * M, 10 * M)), on(5, p(36 * M, 10 * M))),
        walks(on(3, p(36 * M, 10 * M)), on(3, p(22 * M, 10 * M))),
    )
}

/// What the meeting of `over_and_under` costs each, with a `level_gap`: how far
/// it goes off the way it goes with the other unit standing far away at rest, in
/// millimetres, and how many ticks later it arrives.
fn what_meeting_costs(level_gap: Coord) -> [(i64, usize); 2] {
    let mesh = platform();
    let settings = CrowdSettings {
        follow: FollowSettings {
            level_gap,
            ..CrowdSettings::default().follow
        },
        ..CrowdSettings::default()
    };
    let (over, under) = over_and_under();
    // More than 8 m from the walks: on the ramp's foot, and on the plaza's
    // east end.
    let far_from_over = stands(on(1, p(30 * M, M)));
    let far_from_under = stands(on(4, p(12 * M, 10 * M)));
    let both = run_with(&mesh, settings, &[over, under], 300);
    let over_alone = run_with(&mesh, settings, &[over, far_from_over], 300);
    let under_alone = run_with(&mesh, settings, &[far_from_under, under], 300);
    let late = |together: &Run, alone: &Run, unit: usize| {
        together.arrived[unit].unwrap() - alone.arrived[unit].unwrap()
    };
    [
        (both.off(&over_alone, 0), late(&both, &over_alone, 0)),
        (both.off(&under_alone, 1), late(&both, &under_alone, 1)),
    ]
}

/// The limit of the rule, measured. A deck 6 m over the ground is told apart
/// from it only within 4 m on the plan (the 6 m less the gap of 2 m): two units
/// that meet, one over the other, steer round each other until they are that
/// near. Each goes 0.62 and 0.63 m off the way it goes alone, and arrives 2
/// ticks late, in a walk of 14 m that takes 67 and 72.
#[test]
fn units_meeting_over_and_under_steer_round_each_other_until_four_metres_apart() {
    assert_eq!(what_meeting_costs(2_000), [(622, 2), (634, 2)]);
}

/// With no gap (`follow.level_gap` 0) they are told apart within 6 m: 0.27 m
/// off, and 1 tick late.
#[test]
fn with_no_gap_they_steer_round_each_other_until_six_metres_apart() {
    assert_eq!(what_meeting_costs(0), [(273, 1), (277, 1)]);
}

/// Two units at rest, one on the plaza and one on the platform right over it,
/// do not push each other. With no heights they overlap, and are pushed.
#[test]
fn units_at_rest_over_each_other_do_not_push_each_other() {
    let mesh = platform();
    let under = stands(on(3, p(30 * M, 10 * M)));
    let over = stands(on(5, p(30 * M, 10 * M)));
    let touching = run(&mesh, &[under, over], 100);
    assert!(touching.places(0).iter().all(|&at| at == under.start));
    assert!(touching.places(1).iter().all(|&at| at == over.start));
    let flat = without_heights(&mesh);
    let pushed = run(&flat, &[under, over], 100);
    assert!(pushed.places(0).iter().any(|&at| at != under.start));
}

// Groups

/// What a group of four did on its way to spots round a goal.
struct Marched {
    /// The tick each member reported `Arrived`, and whether it was on the
    /// level of its spot then.
    arrived: Vec<Option<(usize, bool)>>,
    group_arrived: bool,
}

impl Marched {
    fn on_the_wrong_level(&self) -> usize {
        self.arrived
            .iter()
            .filter(|arrival| matches!(arrival, Some((_, false))))
            .count()
    }

    fn arrived(&self) -> usize {
        self.arrived.iter().flatten().count()
    }
}

/// Four units that stand at `starts`, sent as one group, as a game sends one,
/// to spots round `goal`: the centre is the ground nearest `goal` that the group
/// can reach on the surface nearest its height, the spots are 2.2 m apart round
/// it and are shared out by `assign`, and the route is from the first unit to
/// the centre. Run for 1000 ticks.
fn march(mesh: &NavMesh, starts: &[Location], goal: Location) -> Marched {
    let mut crowd = Crowd::new(CrowdSettings::default());
    let ids: Vec<AgentId> = starts
        .iter()
        .map(|&at| crowd.add(spec(), at, Angle::ZERO))
        .collect();
    assert_eq!(ids.len(), 4);
    let heart = mesh
        .nearest_reachable_at(starts[0], goal.point, mesh.height_at(goal), 2 * M)
        .expect("ground to go to");
    let spots = mesh.spots_round_at(heart, ids.len(), 2_200);
    assert_eq!(spots.len(), ids.len());
    let route = mesh.find_path_between(starts[0], heart).expect("a route");
    let from: Vec<Point> = starts.iter().map(|at| at.point).collect();
    let to: Vec<Point> = spots.iter().map(|spot| spot.point).collect();
    let mine: Vec<Location> = assign(&from, &to).iter().map(|&k| spots[k]).collect();
    let group = crowd.move_group(&[mesh], &ids, route, &mine).unwrap();
    let mut marched = Marched {
        arrived: vec![None; ids.len()],
        group_arrived: false,
    };
    let mut events = Vec::new();
    for tick in 0..1_000 {
        crowd.tick(&[mesh], &mut events);
        for event in &events {
            match *event {
                Event::Arrived(id) => {
                    let k = ids.iter().position(|&other| other == id).unwrap();
                    let at = crowd.agent(id).unwrap().at;
                    let (own, spot) = (mesh.height_at(at), mesh.height_at(mine[k]));
                    let level = i64::from((own - spot).abs())
                        <= i64::from(FollowSettings::default().level_gap)
                            + dist(at.point, mine[k].point);
                    marched.arrived[k] = Some((tick, level));
                }
                Event::GroupArrived(id) => marched.group_arrived |= id == group,
                _ => {}
            }
        }
    }
    marched
}

/// Four units on the plaza go to spots round the middle of the platform, up
/// the ramp: every one arrives on the platform and the group arrives. (The
/// same four with members that go by the plan alone, as before, do the same on
/// this scene, on the same ticks, so it does not tell the two apart.)
#[test]
fn a_group_goes_up_a_ramp_to_spots_on_a_platform() {
    let mesh = platform();
    let goal = on(5, p(30 * M, 10 * M));
    let starts = [(35, 2), (32, 2), (35, 4), (32, 4)].map(|(x, y)| on(1, p(x * M, y * M)));
    let marched = march(&mesh, &starts, goal);
    assert_eq!(marched.arrived(), 4);
    assert_eq!(marched.on_the_wrong_level(), 0);
    assert!(marched.group_arrived);
}

/// Four units on the ground of a block map go to spots round the middle of a
/// deck of the other storey: six scenes. On the same scenes, the same code
/// with members that follow the route by the plan, as before, has members that
/// report `Arrived` on the ground under their spots, or on the deck over their
/// spots (3 members of 4 on the first scene, which is the walk from the ground
/// at (18 m, 2 m) to the deck at (6 m, 22 m) of seed 15, and in it one never
/// arrives and the group is not done; and 4 of 4 on each of the others, where
/// the group is done). Here every member arrives on the level of its spot, and the
/// group arrives, on all six. (Measured once, with a loop that is not kept,
/// over the 7578 walks of seeds 1 to 20 from each ground cell with an even sum
/// of column and row to each deck: members by the plan reported on the wrong
/// level in 689 of them, 2094 members in all; members by the level, in none.)
#[test]
fn a_group_goes_to_spots_on_another_storey_and_arrives_on_their_level() {
    // (seed, ground cell, deck cell)
    let scenes = [
        (15, (4, 0), (1, 5)),
        (15, (4, 0), (1, 4)),
        (2, (0, 6), (3, 2)),
        (16, (0, 0), (11, 3)),
        (18, (2, 6), (5, 1)),
        (20, (7, 9), (3, 4)),
    ];
    for (seed, from, to) in scenes {
        let map = BlockMap::new(seed);
        let goal = Location {
            poly: map.deck(to.0, to.1).expect("a deck"),
            point: map.centre(to.0, to.1),
        };
        let ground = map.ground(from.0, from.1).expect("ground");
        let centre = map.centre(from.0, from.1);
        let starts = [
            (-1_100, -1_100),
            (1_100, -1_100),
            (-1_100, 1_100),
            (1_100, 1_100),
        ]
        .map(|(dx, dy)| Location {
            poly: ground,
            point: p(centre.x + dx, centre.y + dy),
        });
        let marched = march(&map.mesh, &starts, goal);
        let what = format!(
            "seed {seed}, ground {from:?}, deck {to:?}: {:?}",
            marched.arrived
        );
        assert_eq!(marched.arrived(), 4, "{what}");
        assert_eq!(marched.on_the_wrong_level(), 0, "{what}");
        assert!(marched.group_arrived, "{what}");
    }
}
