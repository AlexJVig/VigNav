//! A unit that drives through its turns, at rest a few centimetres from a
//! point of its route where the route turns round the corner of a building.
//! What such a unit wants follows its nose, so what it chose turned with its
//! nose, and its nose turned to what it chose: it could stand and turn to and
//! fro and never get away.
//!
//! The ground is open, with the building and in some cases a second one. The
//! kind is the large one of [`turning_kinds`].

use super::support::*;

/// Half the side of the ground, in millimetres.
const HALF_SIDE: i32 = 100 * M;

/// The most ticks a unit is given. Each arrives in fewer than 200.
const TICKS: usize = 300;

/// One start beside the corner. The corner is at (0, 0), angles are in degrees
/// round from the east, and the unit is `near` millimetres from the corner at
/// the bearing `from`.
#[derive(Clone, Copy, Debug)]
struct Case {
    pivot: i32,
    /// The bearing of the second building, or 0 for none.
    wall: i32,
    near: i32,
    from: i32,
    heading: i32,
}

#[rustfmt::skip]
const CASES: [Case; 4] = [
    Case { pivot: 2, wall: 0, near: 115, from: 326, heading: -10 },
    Case { pivot: 5, wall: 0, near: 50, from: 0, heading: 315 },
    Case { pivot: 15, wall: 65, near: 50, from: 326, heading: -10 },
    Case { pivot: 30, wall: 75, near: 50, from: 326, heading: -10 },
];

fn angle(degrees: i32) -> Angle {
    Angle(((i64::from(degrees.rem_euclid(360)) << 32) / 360) as u32)
}

/// The point `far` millimetres from (0, 0) at the bearing `degrees`.
fn along(degrees: i32, far: i32) -> Point {
    let (cos, sin) = angle(degrees).unit();
    let part = |unit: i32| ((i64::from(unit) * i64::from(far)) >> 30) as i32;
    p(part(cos), part(sin))
}

/// Open ground with a building whose corner is at (0, 0) and, unless `wall` is
/// 0, a building 10 m square whose face is 600 mm from that corner at the
/// bearing `wall`.
fn ground(wall: i32) -> NavMesh {
    let side = HALF_SIDE;
    let corners = [
        p(-side, -side),
        p(side, -side),
        p(side, side),
        p(-side, side),
    ];
    let mut mesh = NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]]).unwrap();
    let building = [p(0, 0), along(225, 10 * M), along(300, 10 * M)];
    mesh.add_obstacle(&building, ObstacleKind::Blocked).unwrap();
    if wall != 0 {
        let at = |out: i32, aside: i32| {
            let (a, b) = (along(wall, out), along(wall + 90, aside));
            p(a.x + b.x, a.y + b.y)
        };
        let block = [
            at(600, -5 * M),
            at(10_600, -5 * M),
            at(10_600, 5 * M),
            at(600, 5 * M),
        ];
        mesh.add_obstacle(&block, ObstacleKind::Blocked).unwrap();
    }
    mesh
}

/// Sends the unit of `case` round the corner and on to the west, with the
/// settings that `settings` gives for its radius, and returns the longest run
/// of ticks that it stood. With a `bystander`, a unit of another side stands
/// firm there. Panics if the unit is reported stalled or does not arrive.
fn round_the_corner(
    case: Case,
    settings: fn(Coord) -> CrowdSettings,
    bystander: Option<Point>,
) -> usize {
    let mesh = ground(case.wall);
    let limits = turning_kinds()[2].1.driving(angle(case.pivot));
    let mut settings = settings(limits.radius);
    settings.follow = settings.follow.with_turn_time(&limits);
    let at = standing(&mesh, along(case.from, case.near));
    let goal = standing(&mesh, along(190, 40 * M));
    let path = mesh.find_path_between(at, goal).unwrap();
    assert_eq!(path.points[1], p(0, 0), "{case:?}: not round the corner");
    let spec = AgentSpec {
        layer: 0,
        limits,
        weight: 1,
    };
    let mut crowd = Crowd::new(settings);
    let unit = crowd.add(spec, at, angle(case.heading));
    crowd.set_route(unit, Follow::new(path));
    if let Some(point) = bystander {
        let other = crowd.add(spec, standing(&mesh, point), Angle::ZERO);
        crowd.set_side(other, 1);
        crowd.set_firm(other, true);
    }
    let mut events = Vec::new();
    let (mut stood, mut longest, mut last) = (0, 0, at.point);
    for tick in 1..=TICKS {
        crowd.tick(&[&mesh], &mut events);
        let view = crowd.agent(unit).unwrap();
        assert!(
            !events.contains(&Event::Stalled(unit)),
            "{case:?}: stalled at tick {tick}, at {:?}",
            view.at.point
        );
        if events.contains(&Event::Arrived(unit)) {
            return longest;
        }
        stood = if view.speed == 0 && view.at.point == last {
            stood + 1
        } else {
            0
        };
        longest = longest.max(stood);
        last = view.at.point;
    }
    panic!("{case:?}: still on its way at {last:?}, having stood for {longest} ticks");
}

/// The ticks that the unit takes to turn a half turn.
fn half_turn() -> usize {
    Angle::HALF.0.div_ceil(turning_kinds()[2].1.turn.0) as usize
}

#[test]
fn a_driving_unit_beside_a_corner_does_not_turn_to_and_fro_for_good() {
    // With nobody near it turns back once and then turns one way only, so it
    // stands for less than a turn there and back.
    for case in CASES {
        for settings in [CrowdSettings::for_radius, CrowdSettings::for_groups] {
            let stood = round_the_corner(case, settings, None);
            assert!(stood <= 2 * half_turn(), "{case:?}: stood {stood} ticks");
        }
    }
}

#[test]
fn nor_does_it_with_a_unit_near() {
    // With a unit within reach it has to turn for longer than a half turn and
    // the patience of avoidance before it stops heeding its nose.
    let patience = CrowdSettings::default().avoid.patience as usize;
    for case in CASES.into_iter().filter(|case| case.wall == 0) {
        for settings in [CrowdSettings::for_radius, CrowdSettings::for_groups] {
            let stood = round_the_corner(case, settings, Some(p(5_400, 5_400)));
            assert!(
                stood <= 2 * half_turn() + patience,
                "{case:?}: stood {stood} ticks"
            );
        }
    }
}
