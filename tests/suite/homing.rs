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
