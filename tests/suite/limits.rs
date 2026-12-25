//! New limits for a unit that a crowd already has (`Crowd::set_limits`), as
//! a game gives a unit that it slows or speeds up while it lives. The unit
//! moves by them from the next tick and keeps everything else. Its radius
//! cannot change. A group still goes at the speed of its slowest member.
//!
//! These are on open ground through a bare `Crowd`. Where a test says that
//! something changes nothing, a second crowd that was not asked, or not asked
//! so often, runs beside the first, and the two are compared after every tick.

use super::support::*;

/// Open ground `width` by `height` metres for units of `radius`.
fn ground(width: usize, height: usize, radius: Coord) -> NavMesh {
    Map::open(width, height)
        .terrain()
        .generate(&Layer::new(radius, 250))
        .unwrap()
}

/// Limits for a unit 1 m across with a top speed of `top` mm a second, which
/// gains as much each second and loses twice as much, as a game does that
/// works them out from the top speed. At 20 ticks a second its top speed is 50
/// times `top` micrometres a tick, and `at_speed(5_000)` is `typical_limits`.
fn at_speed(top: u32) -> Kinematics {
    Kinematics::per_second(500, top, top, 2 * top, 6_000, 20)
}

/// Adds a unit of `limits` on layer `layer` at `at`.
fn add(crowd: &mut Crowd, mesh: &NavMesh, layer: u16, at: Point, limits: Kinematics) -> AgentId {
    let spec = AgentSpec {
        layer,
        limits,
        weight: 1,
    };
    crowd.add(spec, standing(mesh, at), Angle::ZERO)
}

/// Sends `unit` to `goal` as a game does, by a route from where it is.
fn send(crowd: &mut Crowd, mesh: &NavMesh, unit: AgentId, goal: Point) {
    let from = crowd.agent(unit).unwrap().at.point;
    let path = mesh.find_path(from, goal, 500).unwrap();
    assert!(crowd.set_route(unit, Follow::new(path)));
}

/// What a game can read of every unit: its view, its home, its spot, its side
/// and whether it was told to stand firm.
type Seen = Vec<(AgentView, Option<Point>, Option<Point>, Option<u16>, bool)>;

fn seen(crowd: &Crowd) -> Seen {
    crowd
        .agents()
        .map(|(id, view)| {
            let spot = crowd.spot(id).map(|spot| spot.point);
            let (side, firm) = (crowd.side(id), crowd.is_firm(id));
            (view, crowd.home(id), spot, side, firm)
        })
        .collect()
}

/// Ticks both crowds `ticks` times, calling `ask` on the first before each
/// tick, and requires them to say the same events and to be seen the same
/// after every one. Returns the events.
fn run_alike(
    first: &mut Crowd,
    second: &mut Crowd,
    mesh: &NavMesh,
    ticks: u32,
    mut ask: impl FnMut(&mut Crowd),
) -> Vec<Event> {
    let (mut here, mut there, mut all) = (Vec::new(), Vec::new(), Vec::new());
    for tick in 0..ticks {
        ask(first);
        first.tick(&[mesh], &mut here);
        second.tick(&[mesh], &mut there);
        assert_eq!(here, there, "the events of tick {tick}");
        assert_eq!(seen(first), seen(second), "after tick {tick}");
        all.extend_from_slice(&here);
    }
    all
}

/// Two units that walk head on at each other, and a group of three of three
/// speeds that crosses their way: the crowd, and each unit with its limits.
fn crossing() -> (NavMesh, Crowd, Vec<(AgentId, Kinematics)>) {
    let mesh = ground(20, 12, 500);
    let mut crowd = Crowd::new(CrowdSettings::default());
    let units: Vec<(AgentId, Kinematics)> = [
        (p(2000, 4000), at_speed(5_000)),
        (p(18_000, 4000), at_speed(4_000)),
        (p(2000, 8000), at_speed(5_000)),
        (p(2000, 9500), at_speed(4_000)),
        (p(3500, 8750), at_speed(3_000)),
    ]
    .into_iter()
    .map(|(at, limits)| (add(&mut crowd, &mesh, 0, at, limits), limits))
    .collect();
    send(&mut crowd, &mesh, units[0].0, p(18_000, 4000));
    send(&mut crowd, &mesh, units[1].0, p(2000, 4000));
    let members: Vec<AgentId> = units[2..].iter().map(|&(id, _)| id).collect();
    send_group_to(&mesh, &mut crowd, &members, p(16_000, 3000), 1100).unwrap();
    (mesh, crowd, units)
}

#[test]
fn a_unit_that_the_crowd_does_not_have_gets_false() {
    let mesh = ground(10, 10, 500);
    let mut crowd = Crowd::new(CrowdSettings::default());
    let gone = add(&mut crowd, &mesh, 0, p(2000, 5000), at_speed(5_000));
    let kept = add(&mut crowd, &mesh, 0, p(8000, 5000), at_speed(5_000));
    assert!(crowd.remove(gone));
    assert!(!crowd.set_limits(gone, at_speed(2_000)));
    assert!(crowd.set_limits(kept, at_speed(2_000)));
    // Nor has a crowd a unit that was added to another one.
    let mut other = Crowd::new(CrowdSettings::default());
    assert!(!other.set_limits(kept, at_speed(5_000)));
}

#[test]
fn another_radius_is_refused_and_the_unit_goes_on_as_it_was() {
    let mesh = ground(20, 10, 500);
    let mut crowd = Crowd::new(CrowdSettings::default());
    let unit = add(&mut crowd, &mesh, 0, p(2000, 5000), at_speed(5_000));
    send(&mut crowd, &mesh, unit, p(18_000, 5000));
    let mut twin = crowd.clone();
    run_alike(&mut crowd, &mut twin, &mesh, 20, |_| {});
    for radius in [499, 501, 0] {
        let limits = Kinematics {
            radius,
            ..at_speed(2_000)
        };
        assert!(!crowd.set_limits(unit, limits), "radius {radius}");
    }
    let events = run_alike(&mut crowd, &mut twin, &mesh, 100, |_| {});
    assert!(events.contains(&Event::Arrived(unit)));
}

#[test]
fn the_limits_a_unit_has_given_to_it_every_tick_change_nothing() {
    let (mesh, mut crowd, units) = crossing();
    let mut twin = crowd.clone();
    let events = run_alike(&mut crowd, &mut twin, &mesh, 250, |crowd| {
        for &(id, limits) in &units {
            assert!(crowd.set_limits(id, limits));
        }
    });
    // The scene is one in which things happen.
    for &(id, _) in &units {
        assert!(events.contains(&Event::Arrived(id)), "{id:?}: {events:?}");
    }
    let done = |event: &Event| matches!(event, Event::GroupArrived(_));
    assert!(events.iter().any(done), "{events:?}");
}

#[test]
fn a_unit_keeps_its_route_group_spot_home_side_and_firmness() {
    let (mesh, mut crowd, units) = crossing();
    // One walker is on its way, one is at rest with a home, a side and told to
    // stand firm, and the group is on its way with its spots.
    let (walker, stander) = (units[0].0, units[1].0);
    assert!(crowd.stop(stander));
    assert!(crowd.place(stander, standing(&mesh, p(18_000, 6000))));
    assert!(crowd.set_side(stander, 3));
    assert!(crowd.set_firm(stander, true));
    let mut events = Vec::new();
    for _ in 0..20 {
        crowd.tick(&[&mesh], &mut events);
    }
    let before = seen(&crowd);
    for &(id, _) in &units {
        assert!(crowd.set_limits(id, at_speed(2_000)));
    }
    assert_eq!(seen(&crowd), before);
    assert_eq!(crowd.home(stander), Some(p(18_000, 6000)));
    assert_eq!(crowd.agent(walker).unwrap().status, Some(Status::Moving));
    assert!(crowd.spot(units[4].0).is_some());
}

/// What a run of one unit from west to east saw, with new limits given to it
/// before tick 50.
struct Changed {
    /// The unit's speed before that tick, and after it and each later one.
    speeds: Vec<u32>,
    /// The tick in which it arrived.
    arrived: u32,
    /// And the tick in which its twin did, which was given none.
    twin: u32,
}

fn change_half_way(old: Kinematics, new: Kinematics) -> Changed {
    let mesh = ground(30, 10, 500);
    let mut crowd = Crowd::new(CrowdSettings::default());
    let unit = add(&mut crowd, &mesh, 0, p(2000, 5000), old);
    send(&mut crowd, &mesh, unit, p(28_000, 5000));
    let mut twin = crowd.clone();
    run_alike(&mut crowd, &mut twin, &mesh, 50, |_| {});
    assert!(crowd.set_limits(unit, new));
    let mut speeds = vec![crowd.agent(unit).unwrap().speed];
    let (mut events, mut arrived) = (Vec::new(), [None, None]);
    for tick in 50..400 {
        for (run, when) in [&mut crowd, &mut twin].into_iter().zip(&mut arrived) {
            run.tick(&[&mesh], &mut events);
            if events.contains(&Event::Arrived(unit)) {
                *when = Some(tick);
            }
        }
        speeds.push(crowd.agent(unit).unwrap().speed);
    }
    let [arrived, twin] = arrived.map(|when| when.expect("the unit arrives"));
    Changed {
        speeds,
        arrived,
        twin,
    }
}

#[test]
fn a_slowed_unit_brakes_to_its_new_top_speed_and_arrives_later() {
    let (old, new) = (at_speed(5_000), at_speed(2_500));
    let run = change_half_way(old, new);
    assert_eq!(run.speeds[0], old.top_speed);
    // From the next tick it brakes, by its new brake and by no more.
    assert_eq!(run.speeds[0] - run.speeds[1], new.brake);
    let braking = run.speeds.iter().position(|&s| s <= new.top_speed).unwrap();
    for pair in run.speeds[..=braking].windows(2) {
        assert!(
            pair[1] < pair[0] && pair[0] - pair[1] <= new.brake,
            "{pair:?}"
        );
    }
    let after = &run.speeds[braking..];
    assert!(after.iter().all(|&s| s <= new.top_speed), "{after:?}");
    assert!(run.arrived > run.twin, "{} and {}", run.arrived, run.twin);
}

#[test]
fn a_unit_sped_up_gains_speed_by_its_new_accel_and_arrives_sooner() {
    let (old, new) = (at_speed(2_500), at_speed(5_000));
    let run = change_half_way(old, new);
    assert_eq!(run.speeds[0], old.top_speed);
    assert_eq!(run.speeds[1] - run.speeds[0], new.accel);
    for pair in run.speeds.windows(2) {
        assert!(pair[1] <= pair[0] + new.accel, "{pair:?}");
    }
    assert_eq!(run.speeds.iter().max(), Some(&new.top_speed));
    assert!(run.arrived < run.twin, "{} and {}", run.arrived, run.twin);
}

/// Gives the units 25 ticks to change their speed, and then requires each to
/// go at the speed said for it, in micrometres a tick, for 5 ticks. A speed is
/// rounded down, so it can be a little under.
fn go(crowd: &mut Crowd, meshes: &[&NavMesh], units: &[(AgentId, u32)]) {
    let mut events = Vec::new();
    for tick in 0..30 {
        crowd.tick(meshes, &mut events);
        for &(id, speed) in units {
            let now = crowd.agent(id).unwrap().speed;
            assert!(
                tick < 25 || (speed - 100..=speed).contains(&now),
                "{id:?} goes at {now} and not at {speed}"
            );
        }
    }
}

#[test]
fn a_group_keeps_the_speed_of_its_slowest_member_as_the_limits_change() {
    // Three units in three lanes, sent east as one group.
    let mesh = ground(60, 12, 500);
    let mut crowd = Crowd::new(CrowdSettings::default());
    let lanes = [3000, 6000, 9000];
    let [a, b, c] = [(lanes[0], 5_000), (lanes[1], 4_000), (lanes[2], 3_000)]
        .map(|(y, top)| add(&mut crowd, &mesh, 0, p(2000, y), at_speed(top)));
    let spots = lanes.map(|y| standing(&mesh, p(55_000, y)));
    let path = mesh.find_path(p(2000, 6000), p(55_000, 6000), 500).unwrap();
    let group = crowd
        .move_group(&[&mesh], &[a, b, c], path, &spots)
        .unwrap();
    let meshes = [&mesh];
    let all = |speed| [(a, speed), (b, speed), (c, speed)];
    go(&mut crowd, &meshes, &all(150_000));
    // The fastest is slowed below the others: all come down to its speed.
    assert!(crowd.set_limits(a, at_speed(2_000)));
    go(&mut crowd, &meshes, &all(100_000));
    // The slowest is made faster: the group goes at the next slowest.
    assert!(crowd.set_limits(a, at_speed(5_000)));
    go(&mut crowd, &meshes, &all(150_000));
    assert!(crowd.set_limits(c, at_speed(6_000)));
    go(&mut crowd, &meshes, &all(200_000));
    // A member that leaves has its own limits, the ones given to it last.
    send(&mut crowd, &mesh, c, p(55_000, lanes[2]));
    assert_eq!(crowd.members(group), Some(&[a, b][..]));
    go(
        &mut crowd,
        &meshes,
        &[(a, 200_000), (b, 200_000), (c, 300_000)],
    );
    // And what is given to it then is nothing to the group.
    assert!(crowd.set_limits(c, at_speed(3_000)));
    go(
        &mut crowd,
        &meshes,
        &[(a, 200_000), (b, 200_000), (c, 150_000)],
    );
    // Nor does a member that has left hold the group back.
    send(&mut crowd, &mesh, b, p(55_000, lanes[1]));
    go(
        &mut crowd,
        &meshes,
        &[(a, 250_000), (b, 200_000), (c, 150_000)],
    );
}

#[test]
fn a_group_sent_by_layer_is_one_group_with_one_speed() {
    let small = ground(40, 12, 500);
    let large = ground(40, 12, 1000);
    let wide = |top| Kinematics {
        radius: 1000,
        ..at_speed(top)
    };
    let mut crowd = Crowd::new(CrowdSettings::default());
    let a = add(&mut crowd, &small, 0, p(2000, 3000), at_speed(5_000));
    let b = add(&mut crowd, &large, 1, p(2000, 8000), wide(4_000));
    let spots = [
        standing(&small, p(37_000, 3000)),
        standing(&large, p(37_000, 8000)),
    ];
    let routes = [
        (
            0,
            small.find_path(p(2000, 3000), spots[0].point, 500).unwrap(),
        ),
        (
            1,
            large.find_path(p(2000, 8000), spots[1].point, 500).unwrap(),
        ),
    ];
    let meshes = [&small, &large];
    crowd
        .move_group_by_layer(&meshes, &[a, b], &routes, &spots)
        .unwrap();
    go(&mut crowd, &meshes, &[(a, 200_000), (b, 200_000)]);
    assert!(crowd.set_limits(b, wide(2_000)));
    go(&mut crowd, &meshes, &[(a, 100_000), (b, 100_000)]);
    assert!(crowd.set_limits(b, wide(6_000)));
    go(&mut crowd, &meshes, &[(a, 250_000), (b, 250_000)]);
}

#[test]
fn a_snapshot_taken_after_the_call_goes_as_the_crowd_does() {
    let (mesh, mut crowd, units) = crossing();
    let mut events = Vec::new();
    for _ in 0..30 {
        crowd.tick(&[&mesh], &mut events);
    }
    // A walker is sped up, and a member of the group slowed.
    assert!(crowd.set_limits(units[1].0, at_speed(6_000)));
    assert!(crowd.set_limits(units[2].0, at_speed(1_500)));
    let mut snapshot = crowd.clone();
    run_alike(&mut crowd, &mut snapshot, &mesh, 200, |_| {});
}
