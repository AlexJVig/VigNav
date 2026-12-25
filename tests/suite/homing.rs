//! A unit at rest that was pushed off its place goes back to it when it is
//! quiet: where the place is, when the unit goes, what it says about it, and
//! when it gives up.
//!
//! These are on open ground through a bare `Crowd`, with a walker sent
//! through a unit at rest to push it off, and nothing else in the way.

use super::support::*;

/// Open ground 40 by 20 m for units 1 m across.
fn ground() -> NavMesh {
    Map::open(40, 20)
        .terrain()
        .generate(&Layer::new(500, 250))
        .unwrap()
}

fn add(crowd: &mut Crowd, mesh: &NavMesh, at: Point) -> AgentId {
    crowd.add(
        AgentSpec {
            layer: 0,
            limits: typical_limits(),
            weight: 1,
        },
        standing(mesh, at),
        Angle::ZERO,
    )
}

/// Sends `unit` to `goal` as a game does, by a route from where it is.
fn send(crowd: &mut Crowd, mesh: &NavMesh, unit: AgentId, goal: Point) {
    let from = crowd.agent(unit).unwrap().at.point;
    let path = mesh.find_path_toward(from, goal, 3000).unwrap();
    assert!(crowd.set_route(unit, Follow::new(path)));
}

/// What a run saw: every event with its tick, and for each tick how far each
/// of the units asked about was from its mark.
struct Seen {
    events: Vec<(u64, Event)>,
    /// Per tick, per unit asked about: the distance from its mark, in mm.
    off: Vec<Vec<i64>>,
}

/// Runs `ticks` ticks and watches `marks`: units and the places they are
/// measured from.
fn run(crowd: &mut Crowd, mesh: &NavMesh, ticks: u32, marks: &[(AgentId, Point)], seen: &mut Seen) {
    let mut events = Vec::new();
    for _ in 0..ticks {
        crowd.tick(&[mesh], &mut events);
        let tick = crowd.tick_count();
        seen.events
            .extend(events.iter().map(|&event| (tick, event)));
        seen.off.push(
            marks
                .iter()
                .map(|&(unit, mark)| dist(crowd.agent(unit).unwrap().at.point, mark))
                .collect(),
        );
    }
}

fn new_seen() -> Seen {
    Seen {
        events: Vec::new(),
        off: Vec::new(),
    }
}

/// The most that unit number `k` of the marks was off its mark, and where
/// in the run that was.
fn furthest(seen: &Seen, k: usize) -> (usize, i64) {
    seen.off
        .iter()
        .enumerate()
        .map(|(tick, offs)| (tick, offs[k]))
        .max_by_key(|&(_, off)| off)
        .unwrap()
}

/// A unit at rest at `home`, and a walker that sets out from the left, along
/// the row of the unit, to the right and so through it.
fn walker_through_a_unit(settings: CrowdSettings) -> (NavMesh, Crowd, AgentId, AgentId, Point) {
    let mesh = ground();
    let mut crowd = Crowd::new(settings);
    let home = p(20_000, 10_000);
    let unit = add(&mut crowd, &mesh, home);
    let walker = add(&mut crowd, &mesh, p(6000, 10_000));
    send(&mut crowd, &mesh, walker, p(36_000, 10_000));
    (mesh, crowd, unit, walker, home)
}

#[test]
fn a_unit_has_a_home_from_the_start_and_has_none_while_it_is_on_a_route() {
    let mesh = ground();
    let mut crowd = Crowd::new(CrowdSettings::default());
    let start = p(10_000, 10_000);
    let unit = add(&mut crowd, &mesh, start);
    assert_eq!(crowd.home(unit), Some(start));
    // A route takes it away, and where it arrives is its home.
    let goal = p(14_000, 10_000);
    send(&mut crowd, &mesh, unit, goal);
    assert_eq!(crowd.home(unit), None);
    let mut seen = new_seen();
    run(&mut crowd, &mesh, 5, &[], &mut seen);
    assert_eq!(crowd.home(unit), None);
    run(&mut crowd, &mesh, 200, &[], &mut seen);
    assert_eq!(crowd.agent(unit).unwrap().status, Some(Status::Arrived));
    assert_eq!(crowd.home(unit), Some(goal));
    // `stop` takes it away, `place` gives a new one.
    assert!(crowd.stop(unit));
    assert_eq!(crowd.home(unit), None);
    let there = standing(&mesh, p(30_000, 4000));
    assert!(crowd.place(unit, there));
    assert_eq!(crowd.home(unit), Some(there.point));
    // A unit that is not in the crowd has none.
    assert!(crowd.remove(unit));
    assert_eq!(crowd.home(unit), None);
}

/// A wall with a gap in it, and a unit that is sent through the gap.
const WALLED: [&str; 5] = [
    "..........#.......",
    "..a.......#.......",
    "..................",
    "..........#....A..",
    "..........#.......",
];

#[test]
fn a_unit_that_asks_for_a_new_route_has_no_home() {
    // A unit put where it cannot see its route asks for another, and until it
    // is given one it has no place to go back to.
    let config = Config {
        radius: 300,
        resolution: 50,
        settings: CrowdSettings {
            follow: FollowSettings {
                lost_reach: 1000,
                ..CrowdSettings::default().follow
            },
            ..CrowdSettings::default()
        },
        ..Config::default()
    };
    let mut run = Scenario::configured(&WALLED, config);
    let unit = run.unit('a');
    let id = run.units[unit].id;
    run.run(5);
    assert_eq!(run.crowd.home(id), None);
    // Near the wall, away from the gap.
    run.place(unit, p(9500, 4500));
    assert_eq!(run.crowd.home(id), Some(p(9500, 4500)));
    run.run(80);
    assert!(
        run.events
            .iter()
            .any(|&(_, event)| event == Event::NeedsRoute(id)),
        "no call for a new route"
    );
    assert_eq!(run.crowd.home(id), None);
    // With no home it stays where it is.
    let at = run.at(unit);
    run.run(100);
    assert_eq!(run.at(unit), at);
}

#[test]
fn a_unit_pushed_off_its_place_goes_back_to_it_once_it_is_quiet() {
    let (mesh, mut crowd, unit, _walker, home) = walker_through_a_unit(CrowdSettings::default());
    let mut seen = new_seen();
    run(&mut crowd, &mesh, 600, &[(unit, home)], &mut seen);
    // It gave way to the walker, by more than a unit's width...
    let (tick, most) = furthest(&seen, 0);
    assert!(most > 1000, "{most} mm at tick {tick}");
    // ...and went back, and is on its place, to within the 100 mm that a
    // unit that arrives is.
    let last = seen.off.last().unwrap()[0];
    assert!(last <= 100, "{last} mm");
    assert_eq!(crowd.home(unit), Some(home));
    // It was never told anything: it was not on a route.
    assert!(!seen.events.iter().any(|&(_, event)| matches!(
        event,
        Event::Arrived(id) | Event::Stalled(id) | Event::NeedsRoute(id) if id == unit
    )));
}

#[test]
fn a_unit_waits_for_quiet_before_it_goes_back() {
    // It starts back only when no unit on its way has been within 4 m of it
    // for 20 ticks: so whenever it gets nearer home, the walker has been at
    // least 4 m away for the 20 ticks before.
    let (mesh, mut crowd, unit, walker, home) = walker_through_a_unit(CrowdSettings::default());
    let mut events = Vec::new();
    let mut gaps = Vec::new();
    let mut offs = Vec::new();
    for _ in 0..600 {
        crowd.tick(&[&mesh], &mut events);
        let (a, b) = (
            crowd.agent(unit).unwrap().at.point,
            crowd.agent(walker).unwrap().at.point,
        );
        gaps.push(dist(a, b));
        offs.push(dist(a, home));
    }
    let worst = offs.iter().copied().max().unwrap();
    assert!(worst > 1000, "{worst}");
    let mut starts = 0;
    for t in 21..offs.len() {
        if offs[t] + 20 < offs[t - 1] {
            starts += 1;
            // The walker is on its way until it arrives, 20 ticks or more
            // before the end of this run, so it counts all of the time.
            let nearest = gaps[t - 20..t].iter().copied().min().unwrap();
            assert!(nearest > 4000, "tick {t}: {nearest} mm");
        }
    }
    assert!(starts > 5, "{starts}");
    assert!(offs.last().unwrap() <= &100);
}

#[test]
fn a_unit_that_is_never_quiet_or_has_a_huge_home_reach_stays_where_it_was_pushed() {
    for settings in [
        CrowdSettings {
            home_quiet: u32::MAX,
            ..CrowdSettings::default()
        },
        CrowdSettings {
            home_reach: Coord::MAX,
            ..CrowdSettings::default()
        },
    ] {
        let (mesh, mut crowd, unit, _walker, home) = walker_through_a_unit(settings);
        let mut seen = new_seen();
        run(&mut crowd, &mesh, 600, &[(unit, home)], &mut seen);
        let (_, most) = furthest(&seen, 0);
        assert!(most > 1000, "{most}");
        let last = seen.off.last().unwrap()[0];
        assert!(last > 1000, "{last} mm");
        assert_eq!(crowd.home(unit), Some(home));
    }
}

#[test]
fn a_unit_does_not_go_back_to_a_home_it_cannot_see_until_it_can() {
    let (mut mesh, mut crowd, unit, walker, home) = walker_through_a_unit(CrowdSettings::default());
    let mut seen = new_seen();
    for _ in 0..400 {
        run(&mut crowd, &mesh, 1, &[(unit, home)], &mut seen);
        if seen.off.last().unwrap()[0] > 1000
            && crowd.agent(walker).unwrap().at.point.x > home.x + 6000
        {
            break;
        }
    }
    let off = seen.off.last().unwrap()[0];
    assert!(off > 1000, "{off}");
    // A block comes down on its place, so that it is not in sight.
    let block = mesh
        .add_obstacle(&rect(19, 9, 21, 11), ObstacleKind::Blocked)
        .unwrap();
    crowd.obstacles_changed();
    let at = crowd.agent(unit).unwrap().at;
    run(&mut crowd, &mesh, 300, &[(unit, home)], &mut seen);
    assert_eq!(crowd.agent(unit).unwrap().at, at);
    assert_eq!(crowd.home(unit), Some(home));
    // The block goes, and it goes back.
    assert!(mesh.remove_obstacle(block));
    crowd.obstacles_changed();
    run(&mut crowd, &mesh, 300, &[(unit, home)], &mut seen);
    assert!(seen.off.last().unwrap()[0] <= 100);
}

#[test]
fn a_unit_that_arrived_stays_arrived_and_raises_no_events_while_it_goes_back() {
    let mesh = ground();
    let mut crowd = Crowd::new(CrowdSettings::default());
    let unit = add(&mut crowd, &mesh, p(10_000, 10_000));
    let goal = p(20_000, 10_000);
    send(&mut crowd, &mesh, unit, goal);
    let mut seen = new_seen();
    run(&mut crowd, &mesh, 300, &[(unit, goal)], &mut seen);
    assert_eq!(crowd.agent(unit).unwrap().status, Some(Status::Arrived));
    // A walker goes through it.
    let walker = add(&mut crowd, &mesh, p(6000, 10_000));
    send(&mut crowd, &mesh, walker, p(36_000, 10_000));
    let before = seen.off.len();
    for _ in 0..600 {
        run(&mut crowd, &mesh, 1, &[(unit, goal)], &mut seen);
        // Its route says it has arrived the whole time.
        assert_eq!(crowd.agent(unit).unwrap().status, Some(Status::Arrived));
    }
    let (_, most) = furthest(&seen, 0);
    assert!(most > 1000, "{most}");
    assert!(seen.off.last().unwrap()[0] <= 100);
    assert!(seen.off.len() > before);
    // One `Arrived`, at the first arrival, and nothing else about it.
    let about: Vec<Event> = seen
        .events
        .iter()
        .map(|&(_, event)| event)
        .filter(|event| match *event {
            Event::Arrived(id) | Event::Stalled(id) | Event::NeedsRoute(id) => id == unit,
            _ => false,
        })
        .collect();
    assert_eq!(about, [Event::Arrived(unit)]);
    assert_eq!(crowd.home(unit), Some(goal));
}

#[test]
fn after_a_crowd_has_passed_an_arrived_unit_is_back_within_200_mm_of_its_goal() {
    let mesh = ground();
    let mut crowd = Crowd::new(CrowdSettings::default());
    let unit = add(&mut crowd, &mesh, p(10_000, 10_000));
    let goal = p(20_000, 10_000);
    send(&mut crowd, &mesh, unit, goal);
    let mut seen = new_seen();
    run(&mut crowd, &mesh, 300, &[(unit, goal)], &mut seen);
    assert_eq!(crowd.agent(unit).unwrap().status, Some(Status::Arrived));
    // Twenty units, in four rows of five, go by on their way to the other
    // side, through the unit's place.
    let walkers: Vec<AgentId> = (0..20)
        .map(|k| {
            let at = p(2000 + 1200 * (k % 5), 7500 + 1200 * (k / 5));
            let walker = add(&mut crowd, &mesh, at);
            send(&mut crowd, &mesh, walker, p(30_000 + 1200 * (k % 5), at.y));
            walker
        })
        .collect();
    run(&mut crowd, &mesh, 600, &[(unit, goal)], &mut seen);
    for &walker in &walkers {
        assert_eq!(
            crowd.agent(walker).unwrap().status,
            Some(Status::Arrived),
            "{walker:?} did not arrive"
        );
    }
    let (tick, most) = furthest(&seen, 0);
    assert!(
        most > 500,
        "{most} mm at tick {tick}: the crowd did not push it"
    );
    let last = seen.off.last().unwrap()[0];
    assert!(last <= 200, "{last} mm");
    assert_eq!(crowd.agent(unit).unwrap().status, Some(Status::Arrived));
}

#[test]
fn members_of_a_group_that_is_gone_still_go_back_to_their_spots() {
    let mesh = ground();
    let mut crowd = Crowd::new(CrowdSettings::default());
    let ids: Vec<AgentId> = (0..4)
        .map(|k| {
            add(
                &mut crowd,
                &mesh,
                p(3000 + 1200 * (k % 2), 8000 + 1200 * (k / 2)),
            )
        })
        .collect();
    let (group, spots) = send_group_to(&mesh, &mut crowd, &ids, p(20_000, 10_000), 1200).unwrap();
    let marks: Vec<(AgentId, Point)> = ids.iter().copied().zip(spots.iter().copied()).collect();
    let mut seen = new_seen();
    run(&mut crowd, &mesh, 600, &marks, &mut seen);
    assert!(
        seen.events
            .iter()
            .any(|&(_, e)| e == Event::GroupArrived(group))
    );
    assert_eq!(crowd.members(group), None);
    // The spot of each member is its home, and the group is gone.
    for &(unit, spot) in &marks {
        assert_eq!(crowd.home(unit), Some(spot));
        assert_eq!(crowd.group_of(unit), None);
    }
    // A walker goes through the middle of them, and when it has passed, they
    // are back on their spots.
    let walker = add(&mut crowd, &mesh, p(6000, 10_000));
    send(&mut crowd, &mesh, walker, p(36_000, 10_000));
    let before = seen.off.len();
    run(&mut crowd, &mesh, 600, &marks, &mut seen);
    let pushed = (0..marks.len())
        .map(|k| seen.off[before..].iter().map(|offs| offs[k]).max().unwrap())
        .max()
        .unwrap();
    assert!(pushed > 500, "{pushed} mm: the walker did not push any");
    for (k, &(unit, _)) in marks.iter().enumerate() {
        let last = seen.off.last().unwrap()[k];
        assert!(last <= 200, "{unit:?} is {last} mm from its spot");
    }
}

#[test]
fn a_unit_that_cannot_get_home_gives_up_and_takes_the_place_it_is_in() {
    let settings = CrowdSettings {
        home_patience: 30,
        ..CrowdSettings::default()
    };
    let (mesh, mut crowd, unit, walker, home) = walker_through_a_unit(settings);
    let mut seen = new_seen();
    // Until the walker has gone by and the unit is away from its place.
    for _ in 0..400 {
        run(&mut crowd, &mesh, 1, &[(unit, home)], &mut seen);
        if seen.off.last().unwrap()[0] > 1000
            && crowd.agent(walker).unwrap().at.point.x > home.x + 6000
        {
            break;
        }
    }
    assert!(seen.off.last().unwrap()[0] > 1000);
    // Another unit comes to rest on the unit's place while it is away.
    let other = add(&mut crowd, &mesh, home);
    run(&mut crowd, &mesh, 400, &[(unit, home)], &mut seen);
    assert_eq!(crowd.home(other), Some(home));
    // It tried for the 30 ticks, and then took the place it was in.
    let now = crowd.agent(unit).unwrap().at.point;
    let new = crowd.home(unit).unwrap();
    assert_ne!(new, home);
    assert!(dist(new, now) <= 300, "{new:?} {now:?}");
    // And it stays there.
    let still = crowd.agent(unit).unwrap().at;
    run(&mut crowd, &mesh, 100, &[(unit, home)], &mut seen);
    assert_eq!(crowd.agent(unit).unwrap().at, still);
}

#[test]
fn units_going_home_are_the_same_in_every_run() {
    let (mesh, mut one, unit, _, home) = walker_through_a_unit(CrowdSettings::default());
    let (_, mut other, _, _, _) = walker_through_a_unit(CrowdSettings::default());
    let (mut a, mut b) = (new_seen(), new_seen());
    for _ in 0..300 {
        run(&mut one, &mesh, 1, &[(unit, home)], &mut a);
        run(&mut other, &mesh, 1, &[(unit, home)], &mut b);
        assert_eq!(a.off.last(), b.off.last());
    }
    assert_eq!(a.events, b.events);
}

// ------------------------------------------- the count of a unit's patience
//
// A unit that goes home can stop without coming home, when it loses sight of
// its home or is told to stand firm, and set out again for the same home. Its
// patience is counted over all those walks, and afresh only when it has been
// at home, when its home is set again, when it gives up, or when it has been
// pushed further off.

/// Half the side, in millimetres, of the square of avoided ground that
/// [`hide`] lays round a home. The home is in it and a unit that has not yet
/// come within 200 mm of its home is out of it, so such a unit has no sight of
/// the home while the square is there: sight does not step up onto ground that
/// costs more.
const PATCH: Coord = 200;

/// Lays avoided ground round `home`.
fn hide(mesh: &mut NavMesh, crowd: &mut Crowd, home: Point) -> ObstacleId {
    let (x, y) = (home.x, home.y);
    let square = [
        p(x - PATCH, y - PATCH),
        p(x + PATCH, y - PATCH),
        p(x + PATCH, y + PATCH),
        p(x - PATCH, y + PATCH),
    ];
    let patch = mesh.add_obstacle(&square, ObstacleKind::Avoid).unwrap();
    crowd.obstacles_changed();
    patch
}

/// Takes up what [`hide`] laid.
fn show(mesh: &mut NavMesh, crowd: &mut Crowd, patch: ObstacleId) {
    assert!(mesh.remove_obstacle(patch));
    crowd.obstacles_changed();
}

/// Runs `ticks` ticks in which `home` is in sight for `shown` ticks and hidden
/// for `hidden` ticks, by turns. Returns the number of the last tick in which
/// `unit` changed place, and in how many ticks it did.
fn run_flickering(
    mesh: &mut NavMesh,
    crowd: &mut Crowd,
    unit: AgentId,
    home: Point,
    (shown, hidden): (u32, u32),
    ticks: u32,
) -> (u32, u32) {
    let mut events = Vec::new();
    let mut patch = None;
    let (mut last, mut moves) = (0, 0);
    let mut at = crowd.agent(unit).unwrap().at;
    for tick in 0..ticks {
        match tick % (shown + hidden) {
            0 => {
                if let Some(patch) = patch.take() {
                    show(mesh, crowd, patch);
                }
            }
            phase if phase == shown => patch = Some(hide(mesh, crowd, home)),
            _ => {}
        }
        crowd.tick(&[mesh], &mut events);
        assert!(events.is_empty(), "tick {tick}: {events:?}");
        let now = crowd.agent(unit).unwrap().at;
        if now != at {
            (last, moves) = (tick + 1, moves + 1);
            at = now;
        }
    }
    if let Some(patch) = patch {
        show(mesh, crowd, patch);
    }
    (last, moves)
}

/// A unit that has been pushed more than a metre off `home` by a walker that
/// has gone on by, and waits for it to be quiet.
fn pushed_off(settings: CrowdSettings) -> (NavMesh, Crowd, AgentId, Point) {
    let (mesh, mut crowd, unit, walker, home) = walker_through_a_unit(settings);
    let mut events = Vec::new();
    for _ in 0..400 {
        crowd.tick(&[&mesh], &mut events);
        if dist(crowd.agent(unit).unwrap().at.point, home) > 1000
            && crowd.agent(walker).unwrap().at.point.x > home.x + 6000
        {
            break;
        }
    }
    assert!(dist(crowd.agent(unit).unwrap().at.point, home) > 1000);
    // The walker goes, so that nothing of it is left in what follows.
    assert!(crowd.remove(walker));
    (mesh, crowd, unit, home)
}

/// A unit that walks 10 mm a tick at most, so that its walks are long beside a
/// patience of [`SHORT`] ticks.
fn slow_limits() -> Kinematics {
    Kinematics::per_second(500, 200, 5_000, 10_000, 6_000, 20)
}

/// A patience that a slow unit walking a metre outlasts many times over, in
/// which it gets 300 mm nearer.
const SHORT: u32 = 30;

fn short_patience() -> CrowdSettings {
    CrowdSettings {
        home_patience: SHORT,
        ..CrowdSettings::default()
    }
}

/// How far `unit` is from `point`, in millimetres.
fn off(crowd: &Crowd, unit: AgentId, point: Point) -> i64 {
    dist(crowd.agent(unit).unwrap().at.point, point)
}

/// Runs until `unit` is no further than `near` from `home`.
fn walk_until(crowd: &mut Crowd, mesh: &NavMesh, unit: AgentId, home: Point, near: i64) {
    let mut events = Vec::new();
    let mut ticks = 0;
    while off(crowd, unit, home) > near {
        assert!(ticks < 2000, "{} mm off", off(crowd, unit, home));
        crowd.tick(&[mesh], &mut events);
        ticks += 1;
    }
}

/// Asserts that `unit` walks all the way to `home`, and still has it.
fn comes_home(crowd: &mut Crowd, mesh: &NavMesh, unit: AgentId, home: Point) {
    let mut events = Vec::new();
    for _ in 0..1000 {
        crowd.tick(&[mesh], &mut events);
    }
    assert_eq!(crowd.home(unit), Some(home), "it gave up");
    let left = off(crowd, unit, home);
    assert!(left <= 100, "{left} mm off");
}

/// Moves `unit` further from `from` by some 900 mm: a unit is put 100 mm from
/// its middle, on the side of `from`, and told to stand firm, so that the
/// whole of the push is `unit`'s, and then taken away again.
fn shove(crowd: &mut Crowd, mesh: &NavMesh, unit: AgentId, from: Point) {
    let at = crowd.agent(unit).unwrap().at.point;
    let gap = dist(at, from);
    let toward = |a: Coord, b: Coord| a + (i64::from(b - a) * 100 / gap) as Coord;
    let post = add(crowd, mesh, p(toward(at.x, from.x), toward(at.y, from.y)));
    crowd.set_firm(post, true);
    let mut events = Vec::new();
    for _ in 0..10 {
        crowd.tick(&[mesh], &mut events);
    }
    assert!(crowd.remove(post));
}

#[test]
fn a_unit_whose_sight_of_home_comes_and_goes_still_gives_up() {
    // Its home is in sight for 20 ticks and then not for 20, over and over, and
    // another unit has come to rest on it, so it cannot get there.
    const PERIOD: u32 = 20;
    let settings = CrowdSettings::default();
    let (mut mesh, mut crowd, unit, home) = pushed_off(settings);
    let other = add(&mut crowd, &mesh, home);
    let (last, _) = run_flickering(&mut mesh, &mut crowd, unit, home, (PERIOD, PERIOD), 4000);
    // It walks only in the ticks in which it sees its home, one in two, and its
    // patience is counted in those. So it has walked the 200 ticks of its
    // patience in 400 ticks. To that come two turns of the flicker (80 ticks)
    // for the walk up to the other unit, in which it still gets nearer, and
    // the 20 quiet ticks before the first walk.
    let bound = 2 * settings.home_patience + 4 * PERIOD + settings.home_quiet;
    assert!(
        last <= bound,
        "it last moved in tick {last}, past the bound of {bound}"
    );
    // It took the place it was at for its home, as it says it does, and rests
    // there.
    let new = crowd.home(unit).unwrap();
    assert_ne!(new, home);
    let left = off(&crowd, unit, new);
    assert!(left <= i64::from(settings.home_reach), "{left} mm off");
    assert_eq!(crowd.home(other), Some(home));
}

#[test]
fn a_unit_that_gets_nearer_keeps_going_home_however_long_it_takes() {
    // Its home is in sight for 5 ticks and then not for 15. At 10 mm a tick it
    // gets no 100 mm nearer in one of those walks: what it gains over several
    // counts, and it is never given up.
    let (mut mesh, mut crowd, unit, home) = pushed_off(short_patience());
    assert!(crowd.set_limits(unit, slow_limits()));
    let (_, moves) = run_flickering(&mut mesh, &mut crowd, unit, home, (5, 15), 4000);
    assert_eq!(crowd.home(unit), Some(home), "it gave up");
    let left = off(&crowd, unit, home);
    assert!(left <= 100, "{left} mm off");
    // It walked for far longer than its patience.
    assert!(moves > 3 * SHORT, "{moves}");
}

#[test]
fn a_unit_pushed_further_off_while_it_waits_has_its_whole_patience_again() {
    let settings = short_patience();
    let (mut mesh, mut crowd, unit, home) = pushed_off(settings);
    assert!(crowd.set_limits(unit, slow_limits()));
    let first = off(&crowd, unit, home);
    // Half of the way home it loses sight of it, stops, and is pushed much
    // further off than it was when it set out.
    walk_until(&mut crowd, &mesh, unit, home, first / 2);
    let patch = hide(&mut mesh, &mut crowd, home);
    for _ in 0..3 {
        shove(&mut crowd, &mesh, unit, home);
    }
    let second = off(&crowd, unit, home);
    assert!(
        second > first + i64::from(settings.home_reach) + 1000,
        "{first} mm, then {second} mm"
    );
    show(&mut mesh, &mut crowd, patch);
    // To get back to where it stopped takes far more than its patience.
    comes_home(&mut crowd, &mesh, unit, home);
}

#[test]
fn a_unit_that_came_back_and_is_pushed_again_has_its_whole_patience_again() {
    let settings = short_patience();
    let (mesh, mut crowd, unit, home) = pushed_off(settings);
    assert!(crowd.set_limits(unit, slow_limits()));
    let first = off(&crowd, unit, home);
    comes_home(&mut crowd, &mesh, unit, home);
    // Pushed off again, no further than the first time.
    shove(&mut crowd, &mesh, unit, p(home.x + 2000, home.y));
    let second = off(&crowd, unit, home);
    assert!(
        second > 700 && second <= first + i64::from(settings.home_reach),
        "{first} mm, then {second} mm"
    );
    comes_home(&mut crowd, &mesh, unit, home);
}

#[test]
fn a_unit_placed_while_its_walk_home_was_stopped_starts_afresh() {
    let settings = short_patience();
    let (mesh, mut crowd, unit, home) = pushed_off(settings);
    assert!(crowd.set_limits(unit, slow_limits()));
    let first = off(&crowd, unit, home);
    walk_until(&mut crowd, &mesh, unit, home, 400);
    // Told to stand firm it stops, short of home. It is then put by a unit
    // that has stood firm for longer, which pushes it off the place it was put
    // at, its new home.
    crowd.set_firm(unit, true);
    let new = p(10_000, 5000);
    let post = add(&mut crowd, &mesh, p(new.x - 100, new.y));
    crowd.set_firm(post, true);
    let mut events = Vec::new();
    for _ in 0..50 {
        crowd.tick(&[&mesh], &mut events);
    }
    assert!(crowd.place(unit, standing(&mesh, new)));
    for _ in 0..10 {
        crowd.tick(&[&mesh], &mut events);
    }
    assert!(crowd.remove(post));
    let second = off(&crowd, unit, new);
    assert!(
        second > 700 && second <= first + i64::from(settings.home_reach),
        "{first} mm, then {second} mm"
    );
    crowd.set_firm(unit, false);
    comes_home(&mut crowd, &mesh, unit, new);
}

#[test]
fn a_unit_sent_off_while_its_walk_home_was_stopped_starts_afresh() {
    // It arrives beside its goal, which a unit that stands firm is on, so its
    // new home is some way from it, and it walks there when that unit goes.
    let settings = CrowdSettings {
        beside_reach: 2000,
        ..short_patience()
    };
    let (mesh, mut crowd, unit, home) = pushed_off(settings);
    let fast = typical_limits();
    assert!(crowd.set_limits(unit, slow_limits()));
    let first = off(&crowd, unit, home);
    walk_until(&mut crowd, &mesh, unit, home, 400);
    assert!(crowd.set_limits(unit, fast));
    let goal = p(10_000, 5000);
    let post = add(&mut crowd, &mesh, goal);
    crowd.set_firm(post, true);
    send(&mut crowd, &mesh, unit, goal);
    let mut events = Vec::new();
    let mut ticks = 0;
    while !events.contains(&Event::Arrived(unit)) {
        assert!(ticks < 2000, "it did not arrive");
        crowd.tick(&[&mesh], &mut events);
        ticks += 1;
    }
    assert!(crowd.set_limits(unit, slow_limits()));
    assert_eq!(crowd.home(unit), Some(goal));
    let second = off(&crowd, unit, goal);
    assert!(
        second > 700 && second <= first + i64::from(settings.home_reach),
        "{first} mm, then {second} mm"
    );
    assert!(crowd.remove(post));
    comes_home(&mut crowd, &mesh, unit, goal);
}

#[test]
fn a_unit_told_to_stand_firm_as_soon_as_it_sets_out_still_gives_up() {
    // Released for 21 ticks, of which it waits the first 20 for quiet, and then
    // told to stand firm for 21: in each turn of 42 ticks it walks in one,
    // the one in which it sets out. Another unit is on its home.
    const HALF: u32 = 21;
    let settings = short_patience();
    let (mesh, mut crowd, unit, home) = pushed_off(settings);
    let other = add(&mut crowd, &mesh, home);
    let mut events = Vec::new();
    let (mut last, mut at) = (0, crowd.agent(unit).unwrap().at);
    for tick in 0..8000 {
        if tick % HALF == 0 {
            crowd.set_firm(unit, tick % (2 * HALF) == 0);
        }
        crowd.tick(&[&mesh], &mut events);
        let now = crowd.agent(unit).unwrap().at;
        if now != at {
            (last, at) = (tick + 1, now);
        }
    }
    // One tick of walking a turn. It starts a little more than a metre off,
    // and the other unit keeps it a metre off, so it gets 100 mm nearer no
    // more than twice: its patience of 30 runs out three times at most.
    let bound = 3 * SHORT * 2 * HALF;
    assert!(
        last <= bound,
        "it last moved in tick {last}, past the bound of {bound}"
    );
    let new = crowd.home(unit).unwrap();
    assert_ne!(new, home);
    let left = off(&crowd, unit, new);
    assert!(left <= i64::from(settings.home_reach), "{left} mm off");
    assert_eq!(crowd.home(other), Some(home));
}
