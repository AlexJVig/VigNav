//! Routes must come out as the same bits everywhere. Lockstep peers on
//! different machines exchange only their inputs, so any difference in a
//! route is a desync.

use super::support::*;
use super::town_map::{Order, Town};
use vignav::avoid::{self, AvoidSettings, Neighbour, Wish};

/// The fingerprint of the routes below. CI runs this on Linux, macOS and
/// Windows, so a platform that computes anything differently fails here.
///
/// A change to the path code that alters any route changes this too. If
/// that is intended, replace the value with the one the failure prints.
const RECORDED: u64 = 0x27ab_09b7_55d2_3f7b;

#[test]
fn routes_match_the_recorded_fingerprint() {
    // FNV-1a over every number of every answer.
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    let mut mix = |value: i64| {
        for byte in value.to_le_bytes() {
            hash = (hash ^ u64::from(byte)).wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    for seed in 1..=6_u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let map = Map::random(&mut rng, 24, 16, 28);
        let mesh = map.navmesh();
        for _ in 0..60 {
            // Any cell, blocked or not, so that snapping is covered too.
            let (start, goal) = (
                map.centre(rng.below(24 * 16)),
                map.centre(rng.below(24 * 16)),
            );
            match mesh.find_path(start, goal, 1500) {
                Ok(path) => {
                    mix(path.points.len() as i64);
                    path.points.iter().for_each(|point| {
                        mix(point.x.into());
                        mix(point.y.into());
                    });
                    path.corridor.iter().for_each(|poly| mix(poly.0.into()));
                }
                Err(error) => mix(-1 - error as i64),
            }
        }
        // The same again with obstacles of both kinds scattered about.
        let mut mesh = mesh;
        let mut edit = mesh.edit_obstacles();
        for k in 0..16_u32 {
            let (x, y) = (rng.below(24_000) as i32, rng.below(16_000) as i32);
            let reach = |rng: &mut Rng| 200 + rng.below(1800) as i32;
            let shape = [
                p(x - reach(&mut rng), y),
                p(x, y - reach(&mut rng)),
                p(x + reach(&mut rng), y),
                p(x, y + reach(&mut rng)),
            ];
            let kind = if k.is_multiple_of(4) {
                ObstacleKind::Avoid
            } else {
                ObstacleKind::Blocked
            };
            edit.add(&shape, kind).unwrap();
        }
        drop(edit);
        for _ in 0..40 {
            let (start, goal) = (
                map.centre(rng.below(24 * 16)),
                map.centre(rng.below(24 * 16)),
            );
            match mesh.find_path_toward(start, goal, 3000) {
                Ok(path) => {
                    mix(path.points.len() as i64);
                    path.points.iter().for_each(|point| {
                        mix(point.x.into());
                        mix(point.y.into());
                    });
                    path.corridor.iter().for_each(|poly| mix(poly.0.into()));
                }
                Err(error) => mix(-1 - error as i64),
            }
        }
    }
    assert_eq!(
        hash, RECORDED,
        "routes changed; if that is intended, set RECORDED to {hash:#018x}"
    );
}

#[test]
fn moving_the_map_moves_the_routes_and_nothing_else() {
    let offset = p(-123_457, 98_761);
    let moved = |q: &Point| p(q.x + offset.x, q.y + offset.y);
    for seed in 1..=4_u64 {
        let seeded = || Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let here = Map::random(&mut seeded(), 20, 14, 25);
        let there = Map::random(&mut seeded(), 20, 14, 25).moved_to(offset);
        let (near_mesh, far_mesh) = (here.navmesh(), there.navmesh());
        let mut rng = Rng(seed);
        for _ in 0..50 {
            let (from, to) = (rng.below(20 * 14), rng.below(20 * 14));
            let near = near_mesh.find_path(here.centre(from), here.centre(to), 1500);
            let far = far_mesh.find_path(there.centre(from), there.centre(to), 1500);
            let expected = near.map(|path| Path {
                points: path.points.iter().map(moved).collect(),
                corridor: path.corridor,
                heights: Vec::new(),
            });
            assert_eq!(far, expected, "seed {seed}, cell {from} to cell {to}");
        }
    }
}

#[test]
fn asking_twice_gives_the_same_route() {
    let mut rng = Rng(42);
    let map = Map::random(&mut rng, 20, 14, 25);
    let (mesh, again) = (map.navmesh(), map.navmesh());
    for _ in 0..100 {
        let (start, goal) = (
            map.centre(rng.below(20 * 14)),
            map.centre(rng.below(20 * 14)),
        );
        let first = mesh.find_path(start, goal, 1500);
        assert_eq!(mesh.find_path(start, goal, 1500), first);
        // A mesh built a second time from the same input answers the same.
        assert_eq!(again.find_path(start, goal, 1500), first);
    }
}

/// The fingerprint of the meshes generated below: every corner and every
/// link of every polygon. Like `RECORDED`, it must come out the same on
/// every platform, and changes only when the generator is meant to.
const RECORDED_GROUND: u64 = 0xdd1d_5240_27d0_ca50;

#[test]
fn generated_meshes_match_the_recorded_fingerprint() {
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    let mut mix = |value: i64| {
        for byte in value.to_le_bytes() {
            hash = (hash ^ u64::from(byte)).wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    for seed in 1..=4_u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let terrain = Map::random(&mut rng, 24, 16, 22).terrain();
        for layer in [
            Layer::new(0, M),
            Layer::new(700, 250),
            Layer::new(1500, 500),
        ] {
            let mesh = terrain.generate(&layer).unwrap();
            mix(mesh.polygon_count() as i64);
            for polygon in 0..mesh.polygon_count() as u32 {
                mesh.corners(PolyId(polygon)).for_each(|q| {
                    mix(q.x.into());
                    mix(q.y.into());
                });
                mesh.neighbors(PolyId(polygon))
                    .for_each(|link| mix(link.map_or(-1, |id| id.0.into())));
            }
        }
    }
    assert_eq!(
        hash, RECORDED_GROUND,
        "generated meshes changed; if that is intended, set RECORDED_GROUND to {hash:#018x}"
    );
}

/// Every answer of the movement code for a few random maps, with obstacles of
/// both kinds, as the numbers it is made of: places, places in micrometres,
/// and everything else. Places are told apart so that a map moved by whole
/// millimetres can be compared with the one it was moved from.
#[derive(Default, PartialEq, Debug)]
struct Answers {
    points: Vec<Point>,
    exact: Vec<(i64, i64)>,
    plain: Vec<i64>,
}

impl Answers {
    fn location(&mut self, at: Location) {
        self.plain.push(at.poly.0.into());
        self.points.push(at.point);
    }

    /// A place that may not have been found: 0 if it was not, and 1 and the
    /// place if it was.
    fn found(&mut self, at: Option<Location>) {
        match at {
            Some(at) => {
                self.plain.push(1);
                self.location(at);
            }
            None => self.plain.push(0),
        }
    }
}

/// Casts, moves, wall searches and units following routes, on maps whose
/// corner is at `origin`. What is asked and what is answered does not depend
/// on `origin`, except by being moved by it.
fn motion_answers(origin: Point) -> Answers {
    let mut answers = Answers::default();
    for seed in 1..=4_u64 {
        let mut world = scattered(seed, origin, true);
        for _ in 0..150 {
            let from = world.spot();
            let reach = |rng: &mut Rng| rng.below(6001) as i32 - 3000;
            let to = p(
                from.point.x + reach(&mut world.rng),
                from.point.y + reach(&mut world.rng),
            );
            match world.mesh.cast(from, to) {
                Ok(there) => {
                    answers.plain.push(0);
                    answers.location(there);
                }
                Err(hit) => {
                    answers.plain.push(1);
                    answers.location(hit.at);
                    answers.points.extend([hit.wall.0, hit.wall.1]);
                }
            }
            answers.location(world.mesh.move_along(from, to));
            let walls = world.mesh.walls_near(from, 3000);
            answers.plain.push(walls.len() as i64);
            for (a, b) in walls {
                answers.points.extend([a, b]);
            }
        }
        let limits = typical_limits();
        for unit in 0..20_u32 {
            let (start, goal) = (world.spot(), world.spot());
            let Ok(path) = world.mesh.find_path_toward(start.point, goal.point, 2000) else {
                answers.plain.push(-1);
                continue;
            };
            let heading = Angle(world.rng.below(1 << 32) as u32);
            let follow = Follow::new(path).with_stagger(unit);
            let at = standing(&world.mesh, start.point);
            let mut run = Drive::new(&world.mesh, at, heading, follow, limits);
            run.run(300);
            for sample in &run.trace {
                answers.location(sample.at);
                answers.exact.push(sample.exact);
                answers.plain.extend([
                    sample.speed.into(),
                    sample.heading.0.into(),
                    sample.status as i64,
                    sample.next as i64,
                ]);
            }
            answers.plain.push(run.trace.len() as i64);
        }
    }
    answers
}

/// The fingerprint of the movement answers above, with the maps at the
/// origin. Like `RECORDED`, it must come out the same on every platform, and
/// changes only when the movement code is meant to change what it answers.
const RECORDED_MOTION: u64 = 0xe63e_dd71_e88f_b18c;

#[test]
fn movement_matches_the_recorded_fingerprint() {
    let answers = motion_answers(p(0, 0));
    // FNV-1a over every number of every answer.
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    let mut mix = |value: i64| {
        for byte in value.to_le_bytes() {
            hash = (hash ^ u64::from(byte)).wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    answers.plain.iter().for_each(|&n| mix(n));
    answers.points.iter().for_each(|q| {
        mix(q.x.into());
        mix(q.y.into());
    });
    answers.exact.iter().for_each(|&(x, y)| {
        mix(x);
        mix(y);
    });
    // The maps must make the answers worth fingerprinting.
    assert!(answers.plain.len() > 20_000, "{}", answers.plain.len());
    assert_eq!(
        hash, RECORDED_MOTION,
        "movement changed; if that is intended, set RECORDED_MOTION to {hash:#018x}"
    );
}

#[test]
fn moving_the_map_by_whole_millimetres_moves_every_answer_by_as_much() {
    let offset = p(-123_457, 98_761);
    let (here, there) = (motion_answers(p(0, 0)), motion_answers(offset));
    assert_eq!(here.plain, there.plain);
    let moved = |q: &Point| p(q.x + offset.x, q.y + offset.y);
    assert_eq!(
        here.points.iter().map(moved).collect::<Vec<_>>(),
        there.points
    );
    let moved_exact = |&(x, y): &(i64, i64)| {
        (
            x + i64::from(offset.x) * 1000,
            y + i64::from(offset.y) * 1000,
        )
    };
    assert_eq!(
        here.exact.iter().map(moved_exact).collect::<Vec<_>>(),
        there.exact
    );
}

// ------------------------------------------------------------ steering

/// A crowd of 30 units on each of four random maps with obstacles of both
/// kinds, run for 400 ticks, as the numbers it answers: every tick, every
/// unit's place, velocity, heading, speed and status, and every event.
/// Places are told apart as in `motion_answers`.
fn steering_answers(origin: Point) -> (Answers, [usize; 5]) {
    let mut answers = Answers::default();
    // How many of each kind of event there were: corners, arrivals, stalls,
    // calls for a new route, and groups that arrived.
    let mut counts = [0; 5];
    for seed in 1..=4_u64 {
        let mut world = scattered(seed, origin, true);
        let mut crowd = Crowd::new(CrowdSettings::default());
        let limits = typical_limits();
        for _ in 0..30 {
            let (start, goal) = (world.spot(), world.spot());
            let weight = [1, 1, 1, 2, 10, 100][world.rng.below(6)];
            let heading = Angle(world.rng.below(1 << 32) as u32);
            let id = crowd.add(
                AgentSpec {
                    layer: 0,
                    limits,
                    weight,
                },
                start,
                heading,
            );
            match world.mesh.find_path_toward(start.point, goal.point, 2000) {
                Ok(path) => {
                    crowd.set_route(id, Follow::new(path));
                }
                Err(_) => answers.plain.push(-1),
            }
        }
        let mut events = Vec::new();
        for _ in 0..400 {
            crowd.tick(&[&world.mesh], &mut events);
            record_crowd(&mut answers, &crowd, &events);
            for &event in &events {
                counts[match event {
                    Event::Corner { .. } => 0,
                    Event::Arrived(_) => 1,
                    Event::Stalled(_) => 2,
                    Event::NeedsRoute(_) => 3,
                    Event::GroupArrived(_) => 4,
                }] += 1;
            }
        }
    }
    (answers, counts)
}

/// Adds what a crowd did in one tick to `answers`.
fn record_crowd(answers: &mut Answers, crowd: &Crowd, events: &[Event]) {
    for (id, view) in crowd.agents() {
        answers.location(view.at);
        answers.plain.extend([
            id.index() as i64,
            view.velocity.x.into(),
            view.velocity.y.into(),
            view.heading.0.into(),
            view.speed.into(),
            view.status.map_or(-1, |status| status as i64),
        ]);
    }
    for &event in events {
        answers.plain.extend(match event {
            Event::Corner { agent, index } => [0, agent.index() as i64, index as i64],
            Event::Arrived(id) => [1, id.index() as i64, 0],
            Event::Stalled(id) => [2, id.index() as i64, 0],
            Event::NeedsRoute(id) => [3, id.index() as i64, 0],
            Event::GroupArrived(group) => [4, group.index() as i64, 0],
        });
    }
    answers.plain.push(events.len() as i64);
}

/// The fingerprint of the steering answers above, with the maps at the
/// origin. Like the others, it must come out the same on every platform and
/// changes only when the crowd is meant to behave differently. It changed
/// when units at rest went back home (0x667b_2822_08ea_a7bd before): a unit
/// that is pushed more than 300 mm from where it was added or arrived walks
/// back once no unit on its way has been within 4 m of it for a second.
const RECORDED_STEERING: u64 = 0xd6d7_506c_2dc7_899d;

#[test]
fn steering_matches_the_recorded_fingerprint() {
    let (answers, counts) = steering_answers(p(0, 0));
    // FNV-1a over every number of every answer.
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    let mut mix = |value: i64| {
        for byte in value.to_le_bytes() {
            hash = (hash ^ u64::from(byte)).wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    answers.plain.iter().for_each(|&n| mix(n));
    answers.points.iter().for_each(|q| {
        mix(q.x.into());
        mix(q.y.into());
    });
    // The crowds must make the answers worth fingerprinting: many units on
    // the move, and the kinds of event that a crowd has most.
    assert!(answers.plain.len() > 200_000, "{}", answers.plain.len());
    assert!(counts[0] > 100 && counts[1] > 20, "{counts:?}");
    assert_eq!(
        hash, RECORDED_STEERING,
        "steering changed; if that is intended, set RECORDED_STEERING to {hash:#018x}"
    );
}

#[test]
fn moving_the_map_moves_every_unit_of_a_crowd_by_as_much() {
    let offset = p(-123_457, 98_761);
    let (here, there) = (steering_answers(p(0, 0)).0, steering_answers(offset).0);
    assert_eq!(here.plain, there.plain);
    let moved = |q: &Point| p(q.x + offset.x, q.y + offset.y);
    assert_eq!(
        here.points.iter().map(moved).collect::<Vec<_>>(),
        there.points
    );
}

#[test]
fn the_same_crowd_built_twice_runs_the_same() {
    assert_eq!(steering_answers(p(0, 0)), steering_answers(p(0, 0)));
}

#[test]
fn a_crowd_cloned_part_way_carries_on_as_the_original_does() {
    let mut world = scattered(2, p(0, 0), true);
    let mut crowd = Crowd::new(CrowdSettings::default());
    for _ in 0..30 {
        let (start, goal) = (world.spot(), world.spot());
        let id = crowd.add(
            AgentSpec {
                layer: 0,
                limits: typical_limits(),
                weight: 1,
            },
            start,
            Angle::ZERO,
        );
        if let Ok(path) = world.mesh.find_path_toward(start.point, goal.point, 2000) {
            crowd.set_route(id, Follow::new(path));
        }
    }
    let mut events = Vec::new();
    for _ in 0..200 {
        crowd.tick(&[&world.mesh], &mut events);
    }
    let mut copy = crowd.clone();
    let (mut a, mut b) = (Answers::default(), Answers::default());
    let mut more = Vec::new();
    for _ in 0..200 {
        crowd.tick(&[&world.mesh], &mut events);
        copy.tick(&[&world.mesh], &mut more);
        assert_eq!(events, more);
        record_crowd(&mut a, &crowd, &events);
        record_crowd(&mut b, &copy, &more);
    }
    assert_eq!(a, b);
    assert_eq!(crowd.tick_count(), copy.tick_count());
}

// -------------------------------------------------------------- groups

/// Spots round goals, who takes which, and three groups of 12 on each of
/// four random maps with obstacles of both kinds, run for 600 ticks, as the
/// numbers they answer: every spot asked for, every assignment, and then, as
/// for any crowd, every tick's places, velocities, statuses and events.
/// Places are told apart as in `motion_answers`.
fn group_answers(origin: Point) -> (Answers, [usize; 5]) {
    let mut answers = Answers::default();
    let mut counts = [0; 5];
    for seed in 1..=4_u64 {
        let mut world = scattered(seed, origin, true);
        // Spots round goals, anywhere, and the units that take them.
        for _ in 0..30 {
            let from = world.spot();
            let goal = world.spot().point;
            let count = 1 + world.rng.below(30);
            let spacing = 400 + world.rng.below(1200) as i32;
            let spots = world.mesh.spots_round(from, goal, count, spacing);
            answers.plain.push(spots.len() as i64);
            spots.iter().for_each(|&spot| answers.location(spot));
            let units: Vec<Point> = (0..spots.len()).map(|_| world.spot().point).collect();
            let points: Vec<Point> = spots.iter().map(|spot| spot.point).collect();
            answers
                .plain
                .extend(assign(&units, &points).iter().map(|&k| k as i64));
        }
        // Three groups, with the speeds of their members different.
        let mut crowd = Crowd::new(CrowdSettings::default());
        for _ in 0..3 {
            // 12 units within a few metres of a place, and a goal 4 to 10 m
            // from it if there is one.
            let base = world.spot().point;
            let mut ids = Vec::new();
            for k in 0..12 {
                let near = p(
                    base.x + world.rng.below(6001) as i32 - 3000,
                    base.y + world.rng.below(6001) as i32 - 3000,
                );
                let start = world.mesh.nearest(near, 4000).unwrap();
                let mut limits = typical_limits();
                limits.top_speed = 150_000 + 25_000 * (k % 5);
                limits.radius = 250;
                ids.push(crowd.add(
                    AgentSpec {
                        layer: 0,
                        limits,
                        weight: [1, 1, 2][k as usize % 3],
                    },
                    start,
                    Angle(world.rng.below(1 << 32) as u32),
                ));
            }
            let mut goal = world.spot();
            for _ in 0..30 {
                let apart = dist(goal.point, base);
                if (4000..=10_000).contains(&apart) {
                    break;
                }
                goal = world.spot();
            }
            let first = crowd.agent(ids[0]).unwrap().at;
            let Ok(path) = world.mesh.find_path_toward(first.point, goal.point, 2000) else {
                answers.plain.push(-1);
                continue;
            };
            let spots = world.mesh.spots_round(first, goal.point, 12, 700);
            if spots.len() < 12 {
                answers.plain.push(-2);
                continue;
            }
            let here: Vec<Point> = ids
                .iter()
                .map(|&id| crowd.agent(id).unwrap().at.point)
                .collect();
            let there: Vec<Point> = spots.iter().map(|spot| spot.point).collect();
            let taken = assign(&here, &there);
            answers.plain.extend(taken.iter().map(|&k| k as i64));
            let mine: Vec<Location> = taken.iter().map(|&k| spots[k]).collect();
            let group = crowd.move_group(&[&world.mesh], &ids, path, &mine);
            answers
                .plain
                .push(group.map_or(-3, |group| group.index() as i64));
        }
        let mut events = Vec::new();
        for _ in 0..600 {
            crowd.tick(&[&world.mesh], &mut events);
            record_crowd(&mut answers, &crowd, &events);
            for &event in &events {
                counts[match event {
                    Event::Corner { .. } => 0,
                    Event::Arrived(_) => 1,
                    Event::Stalled(_) => 2,
                    Event::NeedsRoute(_) => 3,
                    Event::GroupArrived(_) => 4,
                }] += 1;
            }
        }
    }
    (answers, counts)
}

/// The fingerprint of the group answers above, with the maps at the origin.
/// Like the others, it must come out the same on every platform and changes
/// only when spots, assignments or groups are meant to behave differently. It
/// changed when units at rest went back home (0x364f_07b2_72ea_e27b before):
/// members that arrived and were pushed off their spots go back to them, and a
/// member that is going back does not take the push of one that is in place.
/// It changed again when members of a group, once it was gone, began to swap
/// homes with mates that were in the way (0x0703_ee7a_5133_b41d before): a
/// member that cannot get to its spot takes the spot of a mate nearer to it,
/// and the mate goes to its spot, so the spots are filled. The steering
/// fingerprint did not change, for nothing there is sent as a group.
const RECORDED_GROUPS: u64 = 0x7fc3_994e_793d_3da1;

#[test]
fn groups_match_the_recorded_fingerprint() {
    let (answers, counts) = group_answers(p(0, 0));
    // FNV-1a over every number of every answer.
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    let mut mix = |value: i64| {
        for byte in value.to_le_bytes() {
            hash = (hash ^ u64::from(byte)).wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    answers.plain.iter().for_each(|&n| mix(n));
    answers.points.iter().for_each(|q| {
        mix(q.x.into());
        mix(q.y.into());
    });
    // The groups must make the answers worth fingerprinting: many units on
    // the move, and some groups that arrive whole.
    assert!(answers.plain.len() > 200_000, "{}", answers.plain.len());
    assert!(
        counts[0] > 100 && counts[1] > 50 && counts[4] >= 3,
        "{counts:?}"
    );
    assert_eq!(
        hash, RECORDED_GROUPS,
        "groups changed; if that is intended, set RECORDED_GROUPS to {hash:#018x}"
    );
}

#[test]
fn moving_the_map_moves_every_spot_and_every_group_by_as_much() {
    let offset = p(-123_457, 98_761);
    let (here, there) = (group_answers(p(0, 0)).0, group_answers(offset).0);
    assert_eq!(here.plain, there.plain);
    let moved = |q: &Point| p(q.x + offset.x, q.y + offset.y);
    assert_eq!(
        here.points.iter().map(moved).collect::<Vec<_>>(),
        there.points
    );
}

#[test]
fn the_same_groups_built_twice_run_the_same() {
    assert_eq!(group_answers(p(0, 0)), group_answers(p(0, 0)));
}

/// The fingerprint of routes on maps that carry cost areas together with
/// obstacles of the other two kinds, hashed as `RECORDED` hashes its routes.
/// Like the others, it must come out the same on every platform, and changes
/// only when a route over cost areas is meant to go another way.
const RECORDED_COSTS: u64 = 0x5d0b_6a97_4772_84ef;

#[test]
fn routes_over_cost_areas_match_the_recorded_fingerprint() {
    // FNV-1a over every number of every answer.
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    let mut mix = |value: i64| {
        for byte in value.to_le_bytes() {
            hash = (hash ^ u64::from(byte)).wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    let (mut routes, mut turned) = (0, 0);
    for seed in 1..=6_u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let map = Map::random(&mut rng, 24, 16, 28);
        let mut mesh = map.navmesh();
        // Obstacles of all three kinds scattered about, and a cost area over a
        // fifth of the free cells, each over its own cell.
        let mut costly = Vec::new();
        let mut edit = mesh.edit_obstacles();
        for k in 0..16_u32 {
            let (x, y) = (rng.below(24_000) as i32, rng.below(16_000) as i32);
            let reach = |rng: &mut Rng| 200 + rng.below(1800) as i32;
            let shape = [
                p(x - reach(&mut rng), y),
                p(x, y - reach(&mut rng)),
                p(x + reach(&mut rng), y),
                p(x, y + reach(&mut rng)),
            ];
            let costs = [1500, 2500, 4000, 8000, u16::MAX];
            match k % 4 {
                0 => {
                    edit.add(&shape, ObstacleKind::Avoid).unwrap();
                }
                1 => {
                    edit.add(&shape, ObstacleKind::Blocked).unwrap();
                }
                _ => {
                    let kind = ObstacleKind::Costly(costs[rng.below(costs.len())]);
                    costly.push(edit.add(&shape, kind).unwrap());
                }
            }
        }
        for cell in (0..24 * 16).filter(|&cell| !map.blocked[cell]) {
            if rng.below(5) == 0 {
                let costs = [1500, 2500, 4000, 8000];
                let kind = ObstacleKind::Costly(costs[rng.below(costs.len())]);
                costly.push(edit.add(&map.cell_corners(cell), kind).unwrap());
            }
        }
        drop(edit);
        // The same ground with the cost areas lifted, to see that they turn
        // some routes: the answers are worth fingerprinting only if they do.
        let mut level = mesh.clone();
        costly
            .iter()
            .for_each(|&id| assert!(level.remove_obstacle(id)));
        for _ in 0..60 {
            // Any cell, blocked or not, so that snapping is covered too.
            let (start, goal) = (
                map.centre(rng.below(24 * 16)),
                map.centre(rng.below(24 * 16)),
            );
            let found = mesh.find_path(start, goal, 1500);
            turned += usize::from(found != level.find_path(start, goal, 1500));
            match found {
                Ok(path) => {
                    routes += 1;
                    mix(path.points.len() as i64);
                    path.points.iter().for_each(|point| {
                        mix(point.x.into());
                        mix(point.y.into());
                    });
                    path.corridor.iter().for_each(|poly| mix(poly.0.into()));
                }
                Err(error) => mix(-1 - error as i64),
            }
        }
        for _ in 0..40 {
            let (start, goal) = (
                map.centre(rng.below(24 * 16)),
                map.centre(rng.below(24 * 16)),
            );
            match mesh.find_path_toward(start, goal, 3000) {
                Ok(path) => {
                    mix(path.points.len() as i64);
                    path.points.iter().for_each(|point| {
                        mix(point.x.into());
                        mix(point.y.into());
                    });
                    path.corridor.iter().for_each(|poly| mix(poly.0.into()));
                }
                Err(error) => mix(-1 - error as i64),
            }
        }
    }
    assert!(
        routes > 250 && turned > 150,
        "{routes} routes, {turned} turned"
    );
    assert_eq!(
        hash, RECORDED_COSTS,
        "routes over cost areas changed; if that is intended, set RECORDED_COSTS to {hash:#018x}"
    );
}

// ---------------------------------------------- followers on cost areas

/// The random map of `scattered` with cost areas laid over it: diamonds like
/// those of walls and ground to avoid, and a cost area over a fifth of the free
/// cells, each over its own cell, in one edit.
fn cost_scattered(seed: u64, origin: Point) -> Scattered {
    let mut world = scattered(seed, origin, true);
    let costs = [1500, 2500, 4000, 8000, u16::MAX];
    let mut edit = world.mesh.edit_obstacles();
    for _ in 0..10 {
        let (x, y) = (
            origin.x + world.rng.below(24_000) as i32,
            origin.y + world.rng.below(16_000) as i32,
        );
        let reach = |rng: &mut Rng| 500 + rng.below(2500) as i32;
        let shape = [
            p(x - reach(&mut world.rng), y),
            p(x, y - reach(&mut world.rng)),
            p(x + reach(&mut world.rng), y),
            p(x, y + reach(&mut world.rng)),
        ];
        let kind = ObstacleKind::Costly(costs[world.rng.below(costs.len())]);
        edit.add(&shape, kind).unwrap();
    }
    for cell in (0..24 * 16).filter(|&cell| !world.map.blocked[cell]) {
        if world.rng.below(5) == 0 {
            let kind = ObstacleKind::Costly(costs[world.rng.below(costs.len() - 1)]);
            edit.add(&world.map.cell_corners(cell), kind).unwrap();
        }
    }
    drop(edit);
    world
}

/// Units that follow routes over maps that carry cost areas, and a crowd of 30
/// that does, as the numbers they answer, on maps whose corner is at `origin`:
/// every tick of every unit driven alone, and every tick of the crowd. Places
/// are told apart as in `motion_answers`. Also how many of the units driven
/// alone arrived, and how many skipped or passed a corner.
fn cost_motion_answers(origin: Point) -> (Answers, usize, usize) {
    let mut answers = Answers::default();
    let (mut arrived, mut routes) = (0, 0);
    for seed in 1..=4_u64 {
        let mut world = cost_scattered(seed, origin);
        let limits = typical_limits();
        for unit in 0..20_u32 {
            let (start, goal) = (world.spot(), world.spot());
            let Ok(path) = world.mesh.find_path_toward(start.point, goal.point, 2000) else {
                answers.plain.push(-1);
                continue;
            };
            let heading = Angle(world.rng.below(1 << 32) as u32);
            let follow = Follow::new(path).with_stagger(unit);
            let at = standing(&world.mesh, start.point);
            let mut run = Drive::new(&world.mesh, at, heading, follow, limits);
            run.run(400);
            routes += 1;
            arrived += usize::from(run.follow.status() == Status::Arrived);
            for sample in &run.trace {
                answers.location(sample.at);
                answers.exact.push(sample.exact);
                answers.plain.extend([
                    sample.speed.into(),
                    sample.heading.0.into(),
                    sample.status as i64,
                    sample.next as i64,
                ]);
            }
            answers.plain.push(run.trace.len() as i64);
        }

        let mut crowd = Crowd::new(CrowdSettings::default());
        for _ in 0..30 {
            let (start, goal) = (world.spot(), world.spot());
            let weight = [1, 1, 1, 2, 10][world.rng.below(5)];
            let heading = Angle(world.rng.below(1 << 32) as u32);
            let spec = AgentSpec {
                layer: 0,
                limits,
                weight,
            };
            let id = crowd.add(spec, start, heading);
            match world.mesh.find_path_toward(start.point, goal.point, 2000) {
                Ok(path) => {
                    crowd.set_route(id, Follow::new(path));
                }
                Err(_) => answers.plain.push(-1),
            }
        }
        let mut events = Vec::new();
        for _ in 0..300 {
            crowd.tick(&[&world.mesh], &mut events);
            record_crowd(&mut answers, &crowd, &events);
        }
    }
    (answers, arrived, routes)
}

/// The fingerprint of the answers above, with the maps at the origin. Like the
/// others, it must come out the same on every platform, and changes only when
/// units that follow routes over cost areas are meant to behave differently.
const RECORDED_COST_MOTION: u64 = 0xfd76_1c3e_b9c9_8540;

#[test]
fn followers_on_cost_areas_match_the_recorded_fingerprint() {
    let (answers, arrived, routes) = cost_motion_answers(p(0, 0));
    // FNV-1a over every number of every answer.
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    let mut mix = |value: i64| {
        for byte in value.to_le_bytes() {
            hash = (hash ^ u64::from(byte)).wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    answers.plain.iter().for_each(|&n| mix(n));
    answers.points.iter().for_each(|q| {
        mix(q.x.into());
        mix(q.y.into());
    });
    answers.exact.iter().for_each(|&(x, y)| {
        mix(x);
        mix(y);
    });
    // The maps must make the answers worth fingerprinting: many units driven
    // alone, most of which arrive, and crowds on the move.
    assert!(
        routes >= 60 && arrived * 10 >= routes * 7,
        "{arrived} of {routes} arrived"
    );
    assert!(answers.plain.len() > 100_000, "{}", answers.plain.len());
    assert_eq!(
        hash, RECORDED_COST_MOTION,
        "followers on cost areas changed; if that is intended, set RECORDED_COST_MOTION to {hash:#018x}"
    );
}

#[test]
fn moving_a_map_of_cost_areas_moves_every_follower_by_as_much() {
    let offset = p(-123_457, 98_761);
    let (here, there) = (
        cost_motion_answers(p(0, 0)).0,
        cost_motion_answers(offset).0,
    );
    assert_eq!(here.plain, there.plain);
    let moved = |q: &Point| p(q.x + offset.x, q.y + offset.y);
    assert_eq!(
        here.points.iter().map(moved).collect::<Vec<_>>(),
        there.points
    );
    let moved_exact = |&(x, y): &(i64, i64)| {
        (
            x + i64::from(offset.x) * 1000,
            y + i64::from(offset.y) * 1000,
        )
    };
    assert_eq!(
        here.exact.iter().map(moved_exact).collect::<Vec<_>>(),
        there.exact
    );
}

#[test]
fn the_same_followers_on_cost_areas_built_twice_run_the_same() {
    assert_eq!(
        cost_motion_answers(p(0, 0)).0,
        cost_motion_answers(p(0, 0)).0
    );
}

// ---------------------------------------------------------------- the town

/// The order of 60 units of two classes across town 1 (see `town_map`; its
/// crowd has the settings of `CrowdSettings::for_radius(3500)`, waits 300
/// ticks and swaps spots after 20), sent as one group with a route for each
/// layer, with a new route for each unit that reports `Stalled` or
/// `NeedsRoute`, run for `ticks` ticks, as the numbers it is made of: every
/// tick, every unit's place, velocity, heading, speed and status and every
/// event, as for any crowd, and the number of new routes given in the tick. The
/// town and the order are made afresh, with their meshes, for each call.
fn town_answers(ticks: u32) -> (Answers, [usize; 6]) {
    let mut answers = Answers::default();
    // How many of each kind of event there were, as in `steering_answers`
    // (corners, arrivals, stalls, calls for a new route, groups that arrived),
    // and then the new routes given.
    let mut counts = [0; 6];
    let town = Town::new(1);
    let mut order = Order::new(&town);
    let mut events = Vec::new();
    for _ in 0..ticks {
        order.crowd.tick(&[&town.small, &town.large], &mut events);
        record_crowd(&mut answers, &order.crowd, &events);
        for &event in &events {
            counts[match event {
                Event::Corner { .. } => 0,
                Event::Arrived(_) => 1,
                Event::Stalled(_) => 2,
                Event::NeedsRoute(_) => 3,
                Event::GroupArrived(_) => 4,
            }] += 1;
        }
        let given = order.reroute(&town, &events);
        answers.plain.push(given as i64);
        counts[5] += given;
    }
    (answers, counts)
}

/// The fingerprint of the town order above, run for 5000 ticks. Like the
/// others, it must come out the same on every platform and changes only when
/// the order is meant to go differently: any change of the crowd, of a group,
/// of a route or of the generated meshes changes it. The stages of Milestone 7
/// each name it in their commit message when they move it.
const RECORDED_TOWN: u64 = 0xeee8_0c3d_d8da_624b;

#[test]
fn the_town_order_matches_the_recorded_fingerprint() {
    let (answers, counts) = town_answers(5000);
    // FNV-1a over every number of every answer.
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    let mut mix = |value: i64| {
        for byte in value.to_le_bytes() {
            hash = (hash ^ u64::from(byte)).wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    answers.plain.iter().for_each(|&n| mix(n));
    answers.points.iter().for_each(|q| {
        mix(q.x.into());
        mix(q.y.into());
    });
    // The order must make the answers worth fingerprinting: 60 units on the
    // move for 5000 ticks, most of them arriving, and routes given again.
    assert!(answers.plain.len() > 1_000_000, "{}", answers.plain.len());
    assert!(
        counts[0] > 500 && counts[1] > 30 && counts[5] > 50,
        "{counts:?}"
    );
    assert_eq!(
        hash, RECORDED_TOWN,
        "the town order changed; if that is intended, set RECORDED_TOWN to {hash:#018x}"
    );
}

#[test]
fn the_same_town_order_built_twice_runs_the_same() {
    assert_eq!(town_answers(500), town_answers(500));
}

// -------------------------------------------------- meshes with heights

/// What the answers below held of what the fingerprint is for, as counts, so
/// that a test can see that it is not empty of it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct HeightCounts {
    /// Places whose height was read, and those of them on a ramp.
    heights: usize,
    on_ramps: usize,
    /// Lookups by height at a point that has a deck over ground: those that
    /// answered with the deck, and those that answered with the ground.
    decks: usize,
    grounds: usize,
    /// Obstacles with a range that were laid on one surface of two over a
    /// point and not on the other.
    on_one_of_two: usize,
    /// Routes found, and those that climb or come down a ramp.
    routes: usize,
    ramp_routes: usize,
    /// Followers, those that arrived, and those that arrived on a deck.
    followers: usize,
    arrived: usize,
    arrived_on_decks: usize,
    /// Units of the crowd that arrived on a deck, and on the ground.
    crowd_on_decks: usize,
    crowd_on_ground: usize,
    /// Groups sent to spots on a deck, and groups that arrived.
    groups_sent: usize,
    groups_arrived: usize,
    /// Ticks in which a unit on a deck was within 2 m on the plan of a unit on
    /// the ground.
    ticks_over: usize,
}

/// The ground or the decks of a block map, or either.
#[derive(Clone, Copy)]
enum Level {
    Ground,
    Deck,
    Any,
}

/// A random place in a polygon: a point inside it, from random weights on its
/// corners. It is worked out from the first corner, so that where the polygon
/// lies does not change what is drawn.
fn place_in(mesh: &NavMesh, poly: PolyId, rng: &mut Rng) -> Location {
    let corners: Vec<Point> = mesh.corners(poly).collect();
    let first = corners[0];
    for _ in 0..20 {
        let weights: Vec<i64> = corners.iter().map(|_| 1 + rng.below(6) as i64).collect();
        let total: i64 = weights.iter().sum();
        let along = |c: fn(&Point) -> i32| {
            let sum: i64 = corners
                .iter()
                .zip(&weights)
                .map(|(q, w)| i64::from(c(q) - c(&first)) * w)
                .sum();
            c(&first) + (sum / total) as i32
        };
        let point = p(along(|q| q.x), along(|q| q.y));
        if mesh.contains(poly, point) {
            return Location { poly, point };
        }
    }
    Location { poly, point: first }
}

/// A block map moved to an origin, the same map with obstacles laid over it,
/// and a generator for what is asked of it.
struct Storeys {
    map: BlockMap,
    /// The map's mesh with the obstacles laid so far.
    mesh: NavMesh,
    rng: Rng,
    grounds: Vec<PolyId>,
    decks: Vec<PolyId>,
}

impl Storeys {
    fn new(seed: u64, origin: Point) -> Self {
        let map = BlockMap::at(seed, origin);
        let (mut grounds, mut decks) = (Vec::new(), Vec::new());
        for row in 0..BlockMap::ROWS {
            for col in 0..BlockMap::COLS {
                grounds.extend(map.ground(col, row));
                decks.extend(map.deck(col, row));
            }
        }
        Self {
            mesh: map.mesh.clone(),
            map,
            rng: Rng(seed.wrapping_mul(0xD1B5_4A32_D192_ED03) | 1),
            grounds,
            decks,
        }
    }

    /// A random place on the ground, on a deck, or on any polygon, one in five
    /// of the last on a ramp.
    fn place(&mut self, level: Level) -> Location {
        let poly = match level {
            Level::Ground => self.grounds[self.rng.below(self.grounds.len())],
            Level::Deck => self.decks[self.rng.below(self.decks.len())],
            Level::Any if self.rng.below(5) == 0 => {
                let ramps = self.map.ramps();
                ramps[self.rng.below(ramps.len())]
            }
            Level::Any => PolyId(self.rng.below(self.map.mesh.polygon_count()) as u32),
        };
        place_in(&self.map.mesh, poly, &mut self.rng)
    }

    /// A random place that no obstacle lies over, if one is found in 50 tries.
    fn free(&mut self, level: Level) -> Location {
        let mut at = self.place(level);
        for _ in 0..50 {
            if self.mesh.cost_at(at).is_some() {
                break;
            }
            at = self.place(level);
        }
        at
    }

    /// A random point over the plan of the map, a little beyond it too.
    fn anywhere(&mut self) -> Point {
        p(
            self.map.origin.x + self.rng.below(50_000) as i32 - 1_000,
            self.map.origin.y + self.rng.below(42_000) as i32 - 1_000,
        )
    }

    /// A random point over a cell that has a deck over ground.
    fn over_both(&mut self) -> Point {
        let both = self.map.both_storeys();
        let (col, row) = both[self.rng.below(both.len())];
        let middle = self.map.centre(col, row);
        p(
            middle.x + self.rng.below(3_801) as i32 - 1_900,
            middle.y + self.rng.below(3_801) as i32 - 1_900,
        )
    }

    /// A random point within 2.5 m of `anchor` on the plan.
    fn near(&mut self, anchor: Point) -> Point {
        p(
            anchor.x + self.rng.below(5_001) as i32 - 2_500,
            anchor.y + self.rng.below(5_001) as i32 - 2_500,
        )
    }

    /// A random height to ask for: from 2 m under the ground to 4 m over the
    /// decks.
    fn height(&mut self) -> Coord {
        self.rng.below(12_001) as i32 - 2_000
    }
}

/// The height of the ground at 150 places, a fifth of them picked from the ramps.
fn read_heights(world: &mut Storeys, answers: &mut Answers, counts: &mut HeightCounts) {
    answers.plain.push(world.map.mesh.polygon_count() as i64);
    answers.plain.push(world.map.ramps().len() as i64);
    for _ in 0..150 {
        let at = world.place(Level::Any);
        let height = world.mesh.height_at(at);
        answers.location(at);
        answers.plain.push(height.into());
        counts.heights += 1;
        counts.on_ramps += usize::from(0 < height && height < BlockMap::RISE);
    }
}

/// Lookups by height at `count` points that are anywhere, over cells that have
/// two storeys, and (if there are `anchors`) near the anchors, each with a
/// random height: `locate_at`, `nearest_at` and `nearest_reachable_at` from a
/// random place, with a reach of 3 m, and for every fourth the spots round the
/// place that `nearest_reachable_at` found. Every polygon at the point, and
/// the cost of the ground of each.
fn look_up_by_height(
    world: &mut Storeys,
    answers: &mut Answers,
    counts: &mut HeightCounts,
    count: usize,
    anchors: &[Point],
) {
    for k in 0..count {
        let at = match k % 3 {
            0 => world.anywhere(),
            1 => world.over_both(),
            _ if anchors.is_empty() => world.over_both(),
            _ => {
                let anchor = anchors[world.rng.below(anchors.len())];
                world.near(anchor)
            }
        };
        let height = world.height();
        let from = world.free(Level::Any);
        answers.points.push(at);
        answers.plain.push(height.into());
        answers.location(from);

        let mesh = &world.mesh;
        let level = |poly: PolyId| mesh.height_at(Location { poly, point: at });
        let all = mesh.locate_all(at);
        answers.plain.push(all.len() as i64);
        for &poly in &all {
            answers.plain.push(poly.0.into());
            let cost = mesh.cost_at(Location { poly, point: at });
            answers.plain.push(cost.map_or(-1, i64::from));
        }
        let located = mesh.locate_at(at, height);
        answers.plain.push(located.map_or(-1, |poly| poly.0.into()));
        // Where a deck is over ground, which of the two the height picked.
        let storeys: Vec<Coord> = all.iter().map(|&poly| level(poly)).collect();
        if storeys.contains(&0) && storeys.contains(&BlockMap::RISE) {
            match located.map(level) {
                Some(BlockMap::RISE) => counts.decks += 1,
                Some(0) => counts.grounds += 1,
                _ => {}
            }
        }
        answers.found(mesh.nearest_at(at, height, 3_000));
        let reached = mesh.nearest_reachable_at(from, at, height, 3_000);
        answers.found(reached);
        if let Some(centre) = reached.filter(|_| k % 4 == 0) {
            let spots = mesh.spots_round_at(centre, 8, 1_500);
            answers.plain.push(spots.len() as i64);
            spots.iter().for_each(|&spot| answers.location(spot));
        }
    }
}

/// An obstacle to lay: its shape, its kind, its range of heights if it has
/// one, and a point inside it.
struct Laid {
    shape: Vec<Point>,
    kind: ObstacleKind,
    range: Option<(Coord, Coord)>,
    inside: Point,
}

/// Whether `laid`, laid alone on the mesh `base`, gives the ground and the deck
/// over `laid.inside` different answers: one of them gone, or at another cost.
/// Ground to avoid gives both the same answers, so it is never counted. `false`
/// if the obstacle has no range, or the point has no ground with a deck over it.
fn lies_on_one_of_two(base: &NavMesh, laid: &Laid) -> bool {
    let Some((low, high)) = laid.range else {
        return false;
    };
    let at = laid.inside;
    let surfaces = base.locate_all(at);
    let find = |wanted: Coord| {
        surfaces
            .iter()
            .copied()
            .find(|&poly| base.height_at(Location { poly, point: at }) == wanted)
    };
    let (Some(ground), Some(deck)) = (find(0), find(BlockMap::RISE)) else {
        return false;
    };
    let mut alone = base.clone();
    alone
        .add_obstacle_between(&laid.shape, laid.kind, low, high)
        .unwrap();
    let seen = alone.locate_all(at);
    let answer = |poly: PolyId| {
        (
            seen.contains(&poly),
            alone.cost_at(Location { poly, point: at }),
        )
    };
    answer(ground) != answer(deck)
}

/// About 12 obstacles laid in one edit, and the lookups again at about 100
/// points near them. The kinds go round (a wall, ground to avoid, a cost area),
/// the ranges go round (none, the ground only, the decks only, both) and so do
/// the shapes (axis-aligned, a diamond, a slanted rectangle), so each kind has
/// every range. Those with a range are over cells that have two storeys, and
/// those with none are anywhere.
fn lay_obstacles(world: &mut Storeys, answers: &mut Answers, counts: &mut HeightCounts) {
    let mut all = Vec::new();
    for k in 0..12_usize {
        // The middle of the shape.
        let (x, y) = if k % 4 != 0 {
            let over = world.over_both();
            (over.x, over.y)
        } else {
            (
                world.map.origin.x + 1_000 + world.rng.below(46_000) as i32,
                world.map.origin.y + 1_000 + world.rng.below(38_000) as i32,
            )
        };
        let (width, height) = (
            1_500 + world.rng.below(6_000) as i32,
            1_500 + world.rng.below(6_000) as i32,
        );
        let shape = match (k / 3) % 3 {
            0 => vec![
                p(x - width / 2, y - height / 2),
                p(x + width / 2, y - height / 2),
                p(x + width / 2, y + height / 2),
                p(x - width / 2, y + height / 2),
            ],
            1 => {
                let reach = |rng: &mut Rng| 1_000 + rng.below(3_500) as i32;
                vec![
                    p(x - reach(&mut world.rng), y),
                    p(x, y - reach(&mut world.rng)),
                    p(x + reach(&mut world.rng), y),
                    p(x, y + reach(&mut world.rng)),
                ]
            }
            _ => {
                let slant = 500 + world.rng.below(3_000) as i32;
                let (left, bottom) = (x - (width + slant) / 2, y - height / 2);
                vec![
                    p(left, bottom),
                    p(left + width, bottom),
                    p(left + width + slant, bottom + height),
                    p(left + slant, bottom + height),
                ]
            }
        };
        let costs = [1_500, 2_500, 4_000, 8_000];
        let kind = match k % 3 {
            0 => ObstacleKind::Blocked,
            1 => ObstacleKind::Avoid,
            _ => ObstacleKind::Costly(costs[world.rng.below(costs.len())]),
        };
        // The ground is at 0 and the decks at the rise: a range that takes the
        // ground only ends under the decks, one that takes the decks only
        // starts over the ground.
        let (below, above) = (world.rng.below(1_501) as i32, world.rng.below(3_001) as i32);
        let range = match k % 4 {
            0 => None,
            1 => Some((-below, world.rng.below(5_001) as i32)),
            2 => Some((
                1_000 + world.rng.below(5_001) as i32,
                BlockMap::RISE + above,
            )),
            _ => Some((-below, BlockMap::RISE + above)),
        };
        all.push(Laid {
            shape,
            kind,
            range,
            inside: p(x, y),
        });
    }
    let mut edit = world.mesh.edit_obstacles();
    for laid in &all {
        match laid.range {
            Some((low, high)) => edit.add_between(&laid.shape, laid.kind, low, high),
            None => edit.add(&laid.shape, laid.kind),
        }
        .unwrap();
    }
    drop(edit);
    answers.plain.push(world.mesh.obstacle_count() as i64);
    for laid in &all {
        counts.on_one_of_two += usize::from(lies_on_one_of_two(&world.map.mesh, laid));
    }
    let anchors: Vec<Point> = all.iter().map(|laid| laid.inside).collect();
    look_up_by_height(world, answers, counts, 100, &anchors);
}

/// Routes between about 60 pairs of places with the obstacles down: from the
/// ground to a deck, from a deck to the ground, and between any two. Returns
/// up to 10 of the routes that go from one storey to the other, with the place
/// each starts from.
fn route_between_places(
    world: &mut Storeys,
    answers: &mut Answers,
    counts: &mut HeightCounts,
) -> Vec<(Location, Path)> {
    let ramps = world.map.ramps().to_vec();
    let half = BlockMap::RISE / 2;
    let mut across = Vec::new();
    for k in 0..60 {
        let (from, to) = match k % 3 {
            0 => (Level::Ground, Level::Deck),
            1 => (Level::Deck, Level::Ground),
            _ => (Level::Any, Level::Any),
        };
        let (start, goal) = (world.place(from), world.place(to));
        answers.location(start);
        answers.location(goal);
        let Some(path) = world.mesh.find_path_between(start, goal) else {
            answers.plain.push(-1);
            continue;
        };
        counts.routes += 1;
        counts.ramp_routes += usize::from(path.corridor.iter().any(|poly| ramps.contains(poly)));
        answers.plain.push(path.points.len() as i64);
        answers.points.extend(path.points.iter().copied());
        answers.plain.push(path.corridor.len() as i64);
        answers
            .plain
            .extend(path.corridor.iter().map(|poly| i64::from(poly.0)));
        answers
            .plain
            .extend(path.heights.iter().map(|&height| i64::from(height)));
        let (first, last) = (path.heights[0], path.heights[path.heights.len() - 1]);
        if (first < half) != (last < half) && across.len() < 10 {
            across.push((start, path));
        }
    }
    across
}

/// Each route followed by a unit with `Follow::new` for up to 600 ticks: where
/// it is every 20 ticks and when it stops, and the status it ends with and the
/// tick on which it was first told one, if it was.
fn follow_routes(
    world: &Storeys,
    routes: Vec<(Location, Path)>,
    answers: &mut Answers,
    counts: &mut HeightCounts,
) {
    for (start, path) in routes {
        let mut run = Drive::new(
            &world.mesh,
            start,
            Angle::ZERO,
            Follow::new(path),
            typical_limits(),
        );
        let mut told = None;
        for _ in 0..600 {
            let said = run.tick();
            if told.is_none() && said.is_some() {
                told = said.map(|status| (run.tick - 1, status));
            }
            if run.follow.status() != Status::Moving && run.mover.speed == 0 {
                break;
            }
        }
        for sample in run.trace.iter().skip(19).step_by(20) {
            answers.location(sample.at);
            answers.exact.push(sample.exact);
        }
        let last = run.trace.last().unwrap();
        answers.location(last.at);
        answers.exact.push(last.exact);
        answers.plain.extend([
            run.trace.len() as i64,
            run.follow.status() as i64,
            told.map_or(-1, |(tick, _)| tick as i64),
            told.map_or(-1, |(_, status)| status as i64),
        ]);
        counts.followers += 1;
        let arrived = run.follow.status() == Status::Arrived;
        counts.arrived += usize::from(arrived);
        let on_a_deck = world.mesh.height_at(run.mover.at) == BlockMap::RISE;
        counts.arrived_on_decks += usize::from(arrived && on_a_deck);
    }
}

/// A crowd of 24 units on the ground and on the decks, each with a route, and
/// a group of 6 that stands on the ground and is sent to spots on a deck, run
/// for 400 ticks and recorded as every crowd is. The units are 1 m across.
fn run_crowd(world: &mut Storeys, answers: &mut Answers, counts: &mut HeightCounts) {
    let mesh = world.mesh.clone();
    let spec = |weight| AgentSpec {
        layer: 0,
        limits: typical_limits(),
        weight,
    };
    let mut crowd = Crowd::new(CrowdSettings::default());
    for k in 0..24 {
        let (from, to) = [
            (Level::Ground, Level::Deck),
            (Level::Deck, Level::Ground),
            (Level::Ground, Level::Ground),
            (Level::Deck, Level::Deck),
        ][k % 4];
        let (start, goal) = (world.free(from), world.free(to));
        let weight = [1, 1, 1, 2, 10][world.rng.below(5)];
        let heading = Angle(world.rng.below(1 << 32) as u32);
        let id = crowd.add(spec(weight), start, heading);
        match mesh.find_path_between(start, goal) {
            Some(path) => {
                crowd.set_route(id, Follow::new(path));
            }
            None => answers.plain.push(-1),
        }
    }

    // Six units in two rows on one cell of ground that no obstacle lies over.
    let mut stand = Vec::new();
    for _ in 0..40 {
        let cell = world.grounds[world.rng.below(world.grounds.len())];
        let corner = mesh.corners(cell).next().unwrap();
        let middle = p(corner.x + BlockMap::CELL / 2, corner.y + BlockMap::CELL / 2);
        let places: Vec<Location> = [
            (-1_400, -700),
            (0, -700),
            (1_400, -700),
            (-1_400, 700),
            (0, 700),
            (1_400, 700),
        ]
        .iter()
        .map(|&(dx, dy)| Location {
            poly: cell,
            point: p(middle.x + dx, middle.y + dy),
        })
        .collect();
        if places.iter().all(|&at| mesh.cost_at(at).is_some()) {
            stand = places;
            break;
        }
    }
    let members: Vec<AgentId> = stand
        .iter()
        .map(|&at| crowd.add(spec(1), at, Angle::ZERO))
        .collect();
    // The goal is a place on a deck: the centre is the point of the mesh that a
    // route from the first member reaches nearest to it and to the height of the
    // decks, and the spots are round the centre, on its surface.
    let goal = world.free(Level::Deck);
    let sent = (!stand.is_empty())
        .then(|| mesh.nearest_reachable_at(stand[0], goal.point, BlockMap::RISE, 3_000))
        .flatten()
        .and_then(|centre| {
            let spots = mesh.spots_round_at(centre, 6, 1_400);
            let path = mesh.find_path_between(stand[0], centre)?;
            (spots.len() == 6).then_some((centre, spots, path))
        });
    match sent {
        Some((centre, spots, path)) => {
            answers.location(centre);
            let from: Vec<Point> = stand.iter().map(|at| at.point).collect();
            let to: Vec<Point> = spots.iter().map(|spot| spot.point).collect();
            let taken = assign(&from, &to);
            answers.plain.extend(taken.iter().map(|&k| k as i64));
            let mine: Vec<Location> = taken.iter().map(|&k| spots[k]).collect();
            let group = crowd.move_group(&[&mesh], &members, path, &mine);
            answers
                .plain
                .push(group.map_or(-3, |group| group.index() as i64));
            counts.groups_sent += usize::from(group.is_some());
        }
        None => answers.plain.push(-2),
    }

    let mut events = Vec::new();
    for _ in 0..400 {
        crowd.tick(&[&mesh], &mut events);
        record_crowd(answers, &crowd, &events);
        for &event in &events {
            match event {
                Event::Arrived(id) => match mesh.height_at(crowd.agent(id).unwrap().at) {
                    BlockMap::RISE => counts.crowd_on_decks += 1,
                    0 => counts.crowd_on_ground += 1,
                    _ => {}
                },
                Event::GroupArrived(_) => counts.groups_arrived += 1,
                _ => {}
            }
        }
        let seen: Vec<(Point, Coord)> = crowd
            .agents()
            .map(|(_, view)| (view.at.point, mesh.height_at(view.at)))
            .collect();
        let over = seen.iter().any(|&(up, height)| {
            height == BlockMap::RISE
                && seen
                    .iter()
                    .any(|&(down, ground)| ground == 0 && dist(up, down) <= 2_000)
        });
        counts.ticks_over += usize::from(over);
    }
}

/// What a mesh with heights answers on block maps of two storeys (seeds 1 to
/// 4), with the corner of each at `origin`: the height of the ground at about
/// 150 places; lookups by height at about 150 points; about 12 obstacles, some
/// with a range of heights, and the lookups again at about 100 points; about 60
/// routes; the 10 or fewer of them that go from one storey to the other, each
/// followed; and a crowd of 24 units and a group of 6, for 400 ticks. What is
/// asked and what is answered does not depend on `origin`, except by being
/// moved by it.
fn height_answers(origin: Point) -> (Answers, HeightCounts) {
    let mut answers = Answers::default();
    let mut counts = HeightCounts::default();
    for seed in 1..=4_u64 {
        let mut world = Storeys::new(seed, origin);
        read_heights(&mut world, &mut answers, &mut counts);
        look_up_by_height(&mut world, &mut answers, &mut counts, 150, &[]);
        lay_obstacles(&mut world, &mut answers, &mut counts);
        let across = route_between_places(&mut world, &mut answers, &mut counts);
        follow_routes(&world, across, &mut answers, &mut counts);
        run_crowd(&mut world, &mut answers, &mut counts);
    }
    (answers, counts)
}

/// The fingerprint of the answers above, with the maps at the origin. Like the
/// others, it must come out the same on every platform, and changes only when
/// heights, lookups by height, obstacles with a range, or what a route, a
/// follower or a crowd does on two levels are meant to answer differently.
const RECORDED_HEIGHTS: u64 = 0xb933_83c0_8cfb_ef6e;

#[test]
fn heights_match_the_recorded_fingerprint() {
    let (answers, counts) = height_answers(p(0, 0));
    // FNV-1a over every number of every answer.
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    let mut mix = |value: i64| {
        for byte in value.to_le_bytes() {
            hash = (hash ^ u64::from(byte)).wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    answers.plain.iter().for_each(|&n| mix(n));
    answers.points.iter().for_each(|q| {
        mix(q.x.into());
        mix(q.y.into());
    });
    answers.exact.iter().for_each(|&(x, y)| {
        mix(x);
        mix(y);
    });
    // The maps must make the answers worth fingerprinting: lookups that pick a
    // deck and ground by height, places on ramps, obstacles with a range that
    // lie on one surface of two, routes that climb and come down ramps,
    // followers and units that arrive on decks, and units on a deck over units
    // on the ground.
    assert!(answers.plain.len() > 200_000, "{}", answers.plain.len());
    assert!(counts.heights == 600 && counts.on_ramps > 100, "{counts:?}");
    assert!(counts.decks > 150 && counts.grounds > 120, "{counts:?}");
    assert!(counts.on_one_of_two >= 10, "{counts:?}");
    assert!(
        counts.routes > 120 && counts.ramp_routes > 100,
        "{counts:?}"
    );
    assert!(
        counts.followers == 40 && counts.arrived >= 30 && counts.arrived_on_decks >= 10,
        "{counts:?}"
    );
    assert!(
        counts.crowd_on_decks > 25 && counts.crowd_on_ground > 20,
        "{counts:?}"
    );
    assert!(
        counts.groups_sent == 4 && counts.groups_arrived >= 1,
        "{counts:?}"
    );
    assert!(counts.ticks_over > 300, "{counts:?}");
    assert_eq!(
        hash, RECORDED_HEIGHTS,
        "heights changed; if that is intended, set RECORDED_HEIGHTS to {hash:#018x}"
    );
}

#[test]
fn moving_a_map_of_two_storeys_moves_every_answer_by_as_much() {
    let offset = p(-123_457, 98_761);
    let ((here, here_counts), (there, there_counts)) =
        (height_answers(p(0, 0)), height_answers(offset));
    // Heights, polygons, statuses, ticks and counts stay as they are.
    assert_eq!(here.plain, there.plain);
    assert_eq!(here_counts, there_counts);
    let moved = |q: &Point| p(q.x + offset.x, q.y + offset.y);
    assert_eq!(
        here.points.iter().map(moved).collect::<Vec<_>>(),
        there.points
    );
    let moved_exact = |&(x, y): &(i64, i64)| {
        (
            x + i64::from(offset.x) * 1000,
            y + i64::from(offset.y) * 1000,
        )
    };
    assert_eq!(
        here.exact.iter().map(moved_exact).collect::<Vec<_>>(),
        there.exact
    );
}

#[test]
fn the_same_maps_of_two_storeys_built_twice_answer_the_same() {
    assert_eq!(height_answers(p(0, 0)), height_answers(p(0, 0)));
}

// ------------------------------------------------------------ driving units

/// What the answers of `turning_answers` must hold for their fingerprint to be
/// worth recording, each count read from the public API. Only the units whose
/// kind drives through its turns (`Turning::Driving`) count, but for the last
/// few.
#[derive(Default, PartialEq, Eq, Debug)]
struct TurningCounts {
    /// Unit-ticks in which a scripted mover moved, without slowing, while it
    /// faced more than a quarter turn off the way it was asked to go. A unit
    /// that slows for its turns only brakes there.
    turned_away: usize,
    /// Ticks in which a mover asked for speed stood because the turn left was
    /// more than its pivot.
    stood_for_pivot: usize,
    /// Ticks in which a follower, more than its stopping distance and its
    /// turning radius from its goal, with no corner ahead, asked less than top
    /// speed of a unit that did not face the way it wanted: the turn cap.
    turn_cap: usize,
    /// Ticks in which a follower asked less than top speed of a unit that
    /// headed straight at a corner, with room to stop further on: the corner
    /// pace.
    corner_pace: usize,
    /// Ticks in which a follower within its turning radius of its goal, with a
    /// quarter turn or more to make, asked for 1 mm a tick: the end of the way.
    end_of_way: usize,
    /// Followers, those that arrived, those whose route turns more than a
    /// quarter turn at a corner, those that start facing more than a quarter
    /// turn off their first leg, and those sent to a goal inside a circle that
    /// they turn in at top speed.
    followers: usize,
    arrived: usize,
    sharp: usize,
    turned_about: usize,
    inside_circle: usize,
    /// Problems for which `avoid::choose` answers a lower speed for a driving
    /// unit than for the same unit made to slow for its turns.
    blocked_nose: usize,
    /// Units of a crowd that arrived, of those that slow for their turns and
    /// of those that drive, and the groups that arrived whole.
    slowing_arrived: usize,
    driving_arrived: usize,
    groups_arrived: usize,
}

/// The radius, in micrometres, of the circle a unit turns in at top speed: its
/// speed over its turn in radians a tick. 683,565,276 is 2^32 / 2π.
fn turning_radius_um(limits: &Kinematics) -> i64 {
    i64::from(limits.top_speed) * 683_565_276 / i64::from(limits.turn.0)
}

/// How far apart two places in micrometres are, rounded down.
fn apart_um(a: (i64, i64), b: (i64, i64)) -> i64 {
    let (dx, dy) = (i128::from(a.0 - b.0), i128::from(a.1 - b.1));
    (dx * dx + dy * dy).unsigned_abs().isqrt() as i64
}

/// The way from one place in micrometres to another, or `None` if they are one.
fn way(from: (i64, i64), to: (i64, i64)) -> Option<Angle> {
    Angle::of(to.0 - from.0, to.1 - from.1)
}

/// A place on the plan, in micrometres.
fn in_um(q: Point) -> (i64, i64) {
    (i64::from(q.x) * 1000, i64::from(q.y) * 1000)
}

/// An angle from nothing to a whole turn.
fn any_way(rng: &mut Rng) -> Angle {
    Angle((rng.below(1 << 16) as u32) << 16)
}

/// The width and depth of a [`Yard`].
const YARD_WIDTH: Coord = 54 * M;
const YARD_DEPTH: Coord = 28 * M;

/// A yard for driving units, made from a seed: 54 m by 28 m of open ground
/// with three walls 2 to 3 m thick that lean as they reach in from the south,
/// the north and the south, each leaving 7 to 9 m to get round its end, two
/// boxes of 1 to 2 m, and four patches of ground to avoid. Walls, boxes and
/// patches are obstacles laid over it.
struct Yard {
    mesh: NavMesh,
    rng: Rng,
    origin: Point,
    /// Where each wall meets the side it reaches in from, and how thick it is.
    walls: [(Coord, Coord); 3],
}

impl Yard {
    /// The yard of `seed`, with its corner at `origin`. What it holds does not
    /// depend on where that is.
    fn new(seed: u64, origin: Point) -> Self {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let mut mesh = Map::open(54, 28).moved_to(origin).navmesh();
        let at = |x: Coord, y: Coord| p(origin.x + x, origin.y + y);
        let mut walls = [(0, 0); 3];
        let mut edit = mesh.edit_obstacles();
        for (k, wall) in walls.iter_mut().enumerate() {
            let x = (12 + 16 * k as Coord) * M;
            let thick = 2 * M + rng.below(1001) as Coord;
            let lean = 3 * M + rng.below(1001) as Coord;
            let gap = 7 * M + rng.below(2001) as Coord;
            let shape = if k == 1 {
                [
                    at(x + lean, gap),
                    at(x + lean + thick, gap),
                    at(x + thick, YARD_DEPTH),
                    at(x, YARD_DEPTH),
                ]
            } else {
                [
                    at(x, 0),
                    at(x + thick, 0),
                    at(x + thick + lean, YARD_DEPTH - gap),
                    at(x + lean, YARD_DEPTH - gap),
                ]
            };
            edit.add(&shape, ObstacleKind::Blocked).unwrap();
            *wall = (x, thick);
        }
        for left in [4 * M, 37 * M] {
            let x = left + rng.below(2001) as Coord;
            let y = 11 * M + rng.below(3001) as Coord;
            let side = M + rng.below(1001) as Coord;
            let shape = [
                at(x, y),
                at(x + side, y),
                at(x + side, y + side),
                at(x, y + side),
            ];
            edit.add(&shape, ObstacleKind::Blocked).unwrap();
        }
        // Patches east of the first wall's foot, so that the way round its end
        // is bare.
        for _ in 0..4 {
            let x = 22 * M + rng.below(32_000) as Coord;
            let y = rng.below(YARD_DEPTH as usize) as Coord;
            let reach = M + rng.below(1501) as Coord;
            let shape = [
                at(x - reach, y),
                at(x, y - reach),
                at(x + reach, y),
                at(x, y + reach),
            ];
            edit.add(&shape, ObstacleKind::Avoid).unwrap();
        }
        drop(edit);
        Self {
            mesh,
            rng,
            origin,
            walls,
        }
    }

    /// The ground nearest to a place given from the yard's corner.
    fn near(&self, x: Coord, y: Coord) -> Location {
        let q = p(self.origin.x + x, self.origin.y + y);
        self.mesh.nearest(q, 2 * M).expect("there is ground near")
    }

    /// A random place on the ground, to the millimetre.
    fn spot(&mut self) -> Location {
        loop {
            let q = p(
                self.origin.x + self.rng.below(YARD_WIDTH as usize) as Coord,
                self.origin.y + self.rng.below(YARD_DEPTH as usize) as Coord,
            );
            if let Some(at) = self.mesh.nearest(q, 0) {
                return at;
            }
        }
    }
}

/// A wish for a scripted mover that faces `facing`: to stop, to go to what is
/// behind it (within an eighth of a turn of straight back), or to go any way at
/// part of its top speed, at its top speed or at twice that.
fn scripted_wish(rng: &mut Rng, facing: Angle, top: u32) -> Velocity {
    let any = any_way(rng);
    match rng.below(7) {
        0 => Velocity::ZERO,
        1 | 2 => {
            let off = Angle((rng.below(1 << 16) as u32) << 14);
            Velocity::of(facing + Angle::HALF + off - Angle(1 << 29), top)
        }
        3 => Velocity::of(any, rng.below(top as usize) as u32),
        4 => Velocity::of(any, 2 * top),
        _ => Velocity::of(any, top),
    }
}

/// A mover of each of the three kinds with each of the three pivots, from a
/// random place of the yard, stepped through 400 ticks of wishes, each held for
/// up to 30 ticks: every place, heading, speed and move.
fn drive_movers(yard: &mut Yard, answers: &mut Answers, counts: &mut TurningCounts) {
    for (_, kind) in turning_kinds() {
        for (_, pivot) in pivots() {
            let limits = kind.driving(pivot);
            let start = yard.spot();
            let mut mover = Mover::new(start, any_way(&mut yard.rng));
            let (mut want, mut held) = (Velocity::ZERO, 0);
            for _ in 0..400 {
                if held == 0 {
                    held = 1 + yard.rng.below(30);
                    want = scripted_wish(&mut yard.rng, mover.heading, limits.top_speed);
                }
                held -= 1;
                let speed = mover.speed;
                let toward =
                    Angle::of(i64::from(want.x), i64::from(want.y)).unwrap_or(mover.heading);
                let moved = mover.step(&yard.mesh, &limits, want);
                let left = mover.heading.between(toward).unsigned_abs();
                counts.turned_away += usize::from(
                    moved != Velocity::ZERO
                        && mover.speed >= speed
                        && left > u64::from(Angle::QUARTER.0),
                );
                counts.stood_for_pivot +=
                    usize::from(want.speed() > 0 && mover.speed == 0 && left > u64::from(pivot.0));
                answers.location(mover.at);
                answers.exact.push(mover.exact());
                answers.plain.extend([
                    i64::from(mover.speed),
                    i64::from(mover.heading.0),
                    i64::from(moved.x),
                    i64::from(moved.y),
                ]);
            }
        }
    }
}

/// Counts what lowers the speed that the route of a driving unit asks for, this
/// tick: the turn cap, the corner pace or the end of the way, each only where
/// nothing else in [`Follow::want`] can.
fn count_wants(run: &Drive, counts: &mut TurningCounts) {
    let (follow, mover, limits) = (&run.follow, &run.mover, &run.limits);
    if follow.status() != Status::Moving {
        return;
    }
    let want = follow.want(mover, limits);
    let Some(toward) = Angle::of(i64::from(want.x), i64::from(want.y)) else {
        return;
    };
    let Some(&target) = follow.points().get(follow.next_index()) else {
        return;
    };
    let (here, corner) = (mover.exact(), in_um(target));
    let ahead = apart_um(here, corner);
    let radius = turning_radius_um(limits);
    // With this far to go or more, stopping there allows top speed.
    let top = i64::from(limits.top_speed);
    let stop = top * (top + i64::from(limits.brake)) / (2 * i64::from(limits.brake));
    // A velocity of top speed can be a micrometre short of it, each axis being
    // rounded.
    let slower = want.speed() + 10 < limits.top_speed;
    // A thousandth of a turn.
    let straight = (1_u64 << 32) / 1_000;
    let off = mover.heading.between(toward).unsigned_abs();
    if follow.next_index() + 1 == follow.points().len() {
        counts.turn_cap += usize::from(slower && off > straight && ahead > stop + radius);
        let after = mover.heading.turn_toward(toward, limits.turn);
        counts.end_of_way += usize::from(
            ahead < radius
                && after.between(toward).unsigned_abs() >= u64::from(Angle::QUARTER.0)
                && (999..=1000).contains(&want.speed()),
        );
    } else {
        // Neither of the other two can lower the speed here. The turn cap
        // allows top speed to a unit that faces this near the way it wants
        // and aims 70 mm off or more, which it does with the corner 200 mm
        // off. Stopping on the goal allows it with 1 m of route to spare.
        let at_corner = way(here, corner)
            .is_some_and(|to| mover.heading.between(to).unsigned_abs() <= straight);
        counts.corner_pace += usize::from(
            slower
                && off <= straight
                && at_corner
                && ahead > 200_000
                && follow.left(mover) * 1000 > stop + 1_000_000,
        );
    }
}

/// Whether a route turns more than a quarter turn at one of its corners.
fn turns_sharply(points: &[Point]) -> bool {
    points.windows(3).any(|w| {
        let (a, b, c) = (in_um(w[0]), in_um(w[1]), in_um(w[2]));
        let (Some(coming), Some(going)) = (way(a, b), way(b, c)) else {
            return false;
        };
        coming.between(going).unsigned_abs() > u64::from(Angle::QUARTER.0)
    })
}

/// Whether `goal` lies inside one of the two circles that a unit facing
/// `heading` at `start` turns in at top speed, one on each hand.
fn inside_a_turning_circle(start: Point, heading: Angle, goal: Point, limits: &Kinematics) -> bool {
    let radius = turning_radius_um(limits);
    [Angle::QUARTER, -Angle::QUARTER].iter().any(|&hand| {
        let out = Velocity::of(heading + hand, radius as u32);
        let (x, y) = in_um(start);
        let centre = (x + i64::from(out.x), y + i64::from(out.y));
        apart_um(centre, in_um(goal)) < radius
    })
}

/// A follower of each of the three kinds with each of the three pivots on each
/// of five routes on the yard: across it round two walls; round one wall and
/// back to the side it came from; to a goal behind the unit; to a goal beside
/// and behind it, inside a circle it turns in; and from the far side round the
/// end of the middle wall. The second and fourth give `stall_ticks` the time of
/// a half turn. Every tick's place, heading, speed and status.
fn drive_followers(yard: &mut Yard, answers: &mut Answers, counts: &mut TurningCounts) {
    let (first, thick) = yard.walls[0];
    for (_, kind) in turning_kinds() {
        for (_, pivot) in pivots() {
            let limits = kind.driving(pivot);
            // Three fifths of the radius of its turn at top speed.
            let off = (turning_radius_um(&limits) * 3 / 5_000) as Coord;
            let routes = [
                (((4 * M, 4 * M), (37 * M, 4 * M)), Angle::QUARTER),
                (
                    ((first - M, 3 * M), (first + thick + M, 3 * M)),
                    Angle::ZERO,
                ),
                (((23 * M, 20 * M), (23 * M, 3 * M)), Angle::QUARTER),
                (
                    ((23 * M, 12 * M), (23 * M + off, 12 * M - off)),
                    Angle::QUARTER,
                ),
                (((50 * M, 24 * M), (23 * M, 24 * M)), Angle::HALF),
            ];
            for (route, (((x, y), (to_x, to_y)), heading)) in routes.into_iter().enumerate() {
                let (start, goal) = (yard.near(x, y), yard.near(to_x, to_y));
                let path = yard
                    .mesh
                    .find_path_between(start, goal)
                    .expect("there is a way round the walls");
                check_route(&yard.mesh, &path, start.point, goal.point);
                answers.plain.push(path.points.len() as i64);
                answers.points.extend(path.points.iter().copied());
                counts.followers += 1;
                counts.sharp += usize::from(turns_sharply(&path.points));
                let first_leg = way(in_um(path.points[0]), in_um(path.points[1]));
                counts.turned_about += usize::from(first_leg.is_some_and(|leg| {
                    heading.between(leg).unsigned_abs() > u64::from(Angle::QUARTER.0)
                }));
                counts.inside_circle += usize::from(inside_a_turning_circle(
                    start.point,
                    heading,
                    goal.point,
                    &limits,
                ));

                let follow = Follow::new(path);
                let mut run = Drive::new(&yard.mesh, start, heading, follow, limits);
                if route % 2 == 1 {
                    run.settings = run.settings.with_turn_time(&limits);
                }
                for _ in 0..600 {
                    count_wants(&run, counts);
                    run.tick();
                    if run.follow.status() != Status::Moving && run.mover.speed == 0 {
                        break;
                    }
                }
                counts.arrived += usize::from(run.follow.status() == Status::Arrived);
                for sample in &run.trace {
                    answers.location(sample.at);
                    answers.exact.push(sample.exact);
                    answers.plain.extend([
                        sample.speed.into(),
                        sample.heading.0.into(),
                        sample.status as i64,
                        sample.next as i64,
                    ]);
                }
                answers.plain.push(run.trace.len() as i64);
            }
        }
    }
}

/// Problems for `avoid::choose` for a driving unit of each kind and pivot, at
/// eight headings round places of the yard, with its nearest walls, a
/// neighbour or two ahead of its nose or beside it, and six ways to want to go:
/// every answer. The same problem is asked for the unit made to slow for its
/// turns, only to count.
fn choose_for_drivers(yard: &mut Yard, answers: &mut Answers, counts: &mut TurningCounts) {
    let settings = AvoidSettings::default();
    let mut walls = Vec::new();
    for (_, kind) in turning_kinds() {
        for (_, pivot) in pivots() {
            let limits = kind.driving(pivot);
            let slowing = Kinematics {
                turning: Turning::Slowing,
                ..limits
            };
            let top = limits.top_speed;
            for k in 0..8_u32 {
                let heading = Angle((k << 29) + yard.rng.below(1 << 28) as u32);
                let at = yard.spot();
                let near = yard.mesh.walls_near(at, 6 * M);
                avoid::nearest_walls(at.point, &near, 8, &mut walls);
                answers.location(at);
                for scene in 0..4 {
                    let mut me = Mover::new(at, heading);
                    me.speed = [top, top / 2, 0][yard.rng.below(3)];
                    me.velocity = Velocity::of(heading, me.speed);
                    let here = me.exact();
                    // A unit whose edge is `gap` millimetres from this one's,
                    // the way `way` from it.
                    let neighbour = |way: Angle, gap: usize, radius: Coord, velocity: Velocity| {
                        let out = (limits.radius + radius) as u32 * 1000 + gap as u32 * 1000;
                        let out = Velocity::of(way, out);
                        Neighbour {
                            at: (here.0 + i64::from(out.x), here.1 + i64::from(out.y)),
                            velocity,
                            radius,
                            weight: 1,
                            standing: false,
                        }
                    };
                    let theirs = [500, limits.radius][yard.rng.below(2)];
                    let near_by = 100 + yard.rng.below(2_900);
                    let further = 3_000 + yard.rng.below(7_000);
                    let hand = [Angle::QUARTER, -Angle::QUARTER][yard.rng.below(2)];
                    let beside = neighbour(
                        heading + hand,
                        near_by / 2,
                        theirs,
                        Velocity::of(heading, top / 2),
                    );
                    let ahead = neighbour(heading, near_by, theirs, Velocity::ZERO);
                    let neighbours = match scene {
                        0 => vec![ahead],
                        1 => vec![beside],
                        2 => vec![ahead, beside],
                        _ => vec![neighbour(
                            heading,
                            further,
                            theirs,
                            Velocity::of(heading + Angle::HALF, top / 2),
                        )],
                    };
                    for turn in [
                        Angle::ZERO,
                        Angle(1 << 28),
                        -Angle(1 << 28),
                        Angle::QUARTER,
                        -Angle::QUARTER,
                        Angle::HALF,
                    ] {
                        let wish = Wish {
                            velocity: Velocity::of(heading + turn, top),
                            left: if yard.rng.below(4) == 0 {
                                2_000 + yard.rng.below(8_000) as u32
                            } else {
                                u32::MAX
                            },
                            waited: yard.rng.below(40) as u32,
                        };
                        let ask = |limits: &Kinematics| {
                            avoid::choose(&me, limits, 1, wish, &neighbours, &walls, &settings)
                        };
                        let chosen = ask(&limits);
                        counts.blocked_nose += usize::from(chosen.speed() < ask(&slowing).speed());
                        answers
                            .plain
                            .extend([i64::from(chosen.x), i64::from(chosen.y)]);
                    }
                }
            }
        }
    }
}

/// One unit of a crowd of `drive_crowd`: what it can do, where it starts and
/// where it is sent.
struct Member {
    limits: Kinematics,
    start: Location,
    goal: Location,
}

/// The three ways a unit of a crowd turns: driving with a pivot of a half turn,
/// driving with a quarter turn, and slowing for its turns.
fn turned_three_ways(limits: Kinematics) -> [Kinematics; 3] {
    [
        limits.driving(Angle::HALF),
        limits.driving(Angle::QUARTER),
        limits,
    ]
}

/// Units of the given kinds, each at a place of `places` at least the two
/// radii and half a metre from those before it, and each sent to a place of
/// `places` of its own.
fn members(kinds: &[Kinematics], places: &[Location], rng: &mut Rng) -> Vec<Member> {
    let mut members: Vec<Member> = Vec::new();
    for &limits in kinds {
        let start = loop {
            let at = places[rng.below(places.len())];
            let clear = members.iter().all(|other| {
                let need = limits.radius + other.limits.radius + M / 2;
                dist(at.point, other.start.point) >= i64::from(need)
            });
            if clear {
                break at;
            }
        };
        members.push(Member {
            limits,
            start,
            goal: places[rng.below(places.len())],
        });
    }
    members
}

/// The members of a group of the given kinds, standing within 5 m of one of
/// `places`, the first of them sent to a place at least 8 m from it.
fn group_members(kinds: &[Kinematics], places: &[Location], rng: &mut Rng) -> Vec<Member> {
    let base = places[rng.below(places.len())].point;
    let near: Vec<Location> = places
        .iter()
        .copied()
        .filter(|at| dist(at.point, base) <= 5_000)
        .collect();
    let far: Vec<Location> = places
        .iter()
        .copied()
        .filter(|at| dist(at.point, base) >= 8_000)
        .collect();
    let mut group = members(kinds, &near, rng);
    group[0].goal = far[rng.below(far.len())];
    group
}

/// A crowd on `mesh` run for 600 ticks: `alone`, each sent by a route of its
/// own, and `together`, sent as one group to spots round the goal of the first
/// of them. Every tick's places, velocities, headings, statuses and events.
fn drive_crowd(
    mesh: &NavMesh,
    alone: &[Member],
    together: &[Member],
    rng: &mut Rng,
    answers: &mut Answers,
    counts: &mut TurningCounts,
) {
    let mut crowd = Crowd::new(CrowdSettings::default());
    let mut slowing = Vec::new();
    let mut add = |crowd: &mut Crowd, member: &Member, rng: &mut Rng| {
        let spec = AgentSpec {
            layer: 0,
            limits: member.limits,
            weight: 1,
        };
        let id = crowd.add(spec, member.start, any_way(rng));
        slowing.push(member.limits.turning == Turning::Slowing);
        id
    };
    for member in alone {
        let id = add(&mut crowd, member, rng);
        match mesh.find_path_between(member.start, member.goal) {
            Some(path) => {
                crowd.set_route(id, Follow::new(path));
            }
            None => answers.plain.push(-1),
        }
    }
    let ids: Vec<AgentId> = together
        .iter()
        .map(|member| add(&mut crowd, member, rng))
        .collect();
    let (first, goal) = (together[0].start, together[0].goal);
    let spots = mesh.spots_round(first, goal.point, ids.len(), 1_500);
    let sent = mesh
        .find_path_between(first, goal)
        .filter(|_| spots.len() == ids.len())
        .and_then(|path| {
            let from: Vec<Point> = together.iter().map(|member| member.start.point).collect();
            let to: Vec<Point> = spots.iter().map(|spot| spot.point).collect();
            let mine: Vec<Location> = assign(&from, &to).iter().map(|&k| spots[k]).collect();
            mine.iter().for_each(|&spot| answers.location(spot));
            crowd.move_group(&[mesh], &ids, path, &mine)
        });
    answers
        .plain
        .push(sent.map_or(-1, |group| group.index() as i64));

    let mut events = Vec::new();
    let mut again = vec![0; slowing.len()];
    for _ in 0..600 {
        crowd.tick(&[mesh], &mut events);
        record_crowd(answers, &crowd, &events);
        for &event in &events {
            match event {
                Event::Arrived(id) => {
                    if slowing[id.index() as usize] {
                        counts.slowing_arrived += 1;
                    } else {
                        counts.driving_arrived += 1;
                    }
                }
                Event::GroupArrived(_) => counts.groups_arrived += 1,
                // As a game does: a new route from the unit's own place, to
                // its spot if it is in a group, up to three times.
                Event::Stalled(id) | Event::NeedsRoute(id) if again[id.index() as usize] < 3 => {
                    again[id.index() as usize] += 1;
                    let from = crowd.agent(id).unwrap().at;
                    match crowd.spot(id) {
                        Some(spot) => {
                            if let Some(path) = mesh.find_path_between(from, spot) {
                                crowd.set_member_route(id, path);
                            }
                        }
                        None => {
                            // The units sent alone were added first.
                            let path = alone
                                .get(id.index() as usize)
                                .and_then(|member| mesh.find_path_between(from, member.goal));
                            if let Some(path) = path {
                                crowd.set_route(id, Follow::new(path));
                            }
                        }
                    }
                }
                _ => {}
            }
        }
    }
}

/// The two crowds of one seed. In a maze, 20 m by 14 m with 14 per cent of it
/// blocked, shrunk by half a metre and with three patches of ground to avoid:
/// 18 small units turned three ways, and a group of six of them. On open ground,
/// 40 m by 30 m with four walls 2 to 3 m thick and three patches of ground to
/// avoid: small units, units of the town's two kinds, turned three ways, and a
/// group of six small ones.
fn drive_crowds(seed: u64, origin: Point, answers: &mut Answers, counts: &mut TurningCounts) {
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
    let at = |x: Coord, y: Coord| p(origin.x + x, origin.y + y);
    let diamond = |x: Coord, y: Coord, reach: Coord| {
        [
            at(x - reach, y),
            at(x, y - reach),
            at(x + reach, y),
            at(x, y + reach),
        ]
    };

    let [small, town_small, town_large] = turning_kinds().map(|(_, limits)| limits);

    // The maze.
    let map = Map::random(&mut rng, 20, 14, 14).moved_to(origin);
    let mut mesh = map.terrain().generate(&Layer::new(500, 250)).unwrap();
    let mut edit = mesh.edit_obstacles();
    for _ in 0..3 {
        let (x, y) = (rng.below(20_000) as Coord, rng.below(14_000) as Coord);
        edit.add(&diamond(x, y, 1_500), ObstacleKind::Avoid)
            .unwrap();
    }
    drop(edit);
    let places: Vec<Location> = (0..map.blocked.len())
        .filter(|&cell| !map.blocked[cell])
        .filter_map(|cell| mesh.nearest(map.centre(cell), 0))
        .collect();
    let three = turned_three_ways(small);
    let alone = members(&three.repeat(6), &places, &mut rng);
    let together = group_members(&three.repeat(2), &places, &mut rng);
    drive_crowd(&mesh, &alone, &together, &mut rng, answers, counts);

    // The open ground.
    let mut mesh = Map::open(40, 30).moved_to(origin).navmesh();
    let mut edit = mesh.edit_obstacles();
    for k in 0..4 {
        let x = (8 + 8 * k) * M + rng.below(2_001) as Coord;
        let y = 6 * M + rng.below(14_001) as Coord;
        let (thick, long) = (
            2 * M + rng.below(1_001) as Coord,
            3 * M + rng.below(3_001) as Coord,
        );
        let wall = [
            at(x, y),
            at(x + thick, y),
            at(x + thick, y + long),
            at(x, y + long),
        ];
        edit.add(&wall, ObstacleKind::Blocked).unwrap();
    }
    for _ in 0..3 {
        let (x, y) = (rng.below(40_000) as Coord, rng.below(30_000) as Coord);
        edit.add(&diamond(x, y, 2_000), ObstacleKind::Avoid)
            .unwrap();
    }
    drop(edit);
    let places: Vec<Location> = (0..600)
        .filter_map(|_| {
            let (x, y) = (rng.below(38_000) as Coord, rng.below(28_000) as Coord);
            mesh.nearest(at(M + x, M + y), 0)
        })
        .collect();
    let mut kinds = turned_three_ways(town_large).to_vec();
    kinds.extend(turned_three_ways(town_small).repeat(2));
    kinds.extend(turned_three_ways(small).repeat(4));
    let alone = members(&kinds, &places, &mut rng);
    let together = group_members(&turned_three_ways(small).repeat(2), &places, &mut rng);
    drive_crowd(&mesh, &alone, &together, &mut rng, answers, counts);
}

/// What units that drive through their turns do, on yards, a maze and open
/// ground made from seeds 1 and 2, with obstacles laid and the corner of each at
/// `origin`: movers stepped through wishes, followers on routes round walls,
/// the answers of `avoid::choose`, and crowds that mix them with units that
/// slow for their turns. What is asked and what is answered does not depend on
/// `origin`, except by being moved by it.
fn turning_answers(origin: Point) -> (Answers, TurningCounts) {
    let mut answers = Answers::default();
    let mut counts = TurningCounts::default();
    for seed in 1..=2_u64 {
        let mut yard = Yard::new(seed, origin);
        drive_movers(&mut yard, &mut answers, &mut counts);
        drive_followers(&mut yard, &mut answers, &mut counts);
        choose_for_drivers(&mut yard, &mut answers, &mut counts);
        drive_crowds(seed, origin, &mut answers, &mut counts);
    }
    (answers, counts)
}

/// The fingerprint of the answers above, with the maps at the origin. Like the
/// others, it must come out the same on every platform, and changes only when
/// what a mover, a follower, avoidance or a crowd does with units that drive is
/// meant to change.
const RECORDED_TURNING: u64 = 0x0f53_bbda_5255_751d;

#[test]
fn driving_units_match_the_recorded_fingerprint() {
    let (answers, counts) = turning_answers(p(0, 0));
    // FNV-1a over every number of every answer.
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    let mut mix = |value: i64| {
        for byte in value.to_le_bytes() {
            hash = (hash ^ u64::from(byte)).wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    answers.plain.iter().for_each(|&n| mix(n));
    answers.points.iter().for_each(|q| {
        mix(q.x.into());
        mix(q.y.into());
    });
    answers.exact.iter().for_each(|&(x, y)| {
        mix(x);
        mix(y);
    });
    // The answers must be worth fingerprinting: units that drive moving while
    // turned away and standing for their pivot, each of the three rules of a
    // follower and the one of avoidance at work, followers on sharp corners,
    // U-turns and goals inside their circle, and crowds in which units that
    // drive and units that slow arrive, and groups that arrive whole.
    assert!(answers.plain.len() > 200_000, "{}", answers.plain.len());
    assert!(
        counts.turned_away > 150 && counts.stood_for_pivot > 400,
        "{counts:?}"
    );
    assert!(
        counts.turn_cap > 150 && counts.corner_pace > 15 && counts.end_of_way > 30,
        "{counts:?}"
    );
    assert!(
        counts.followers == 90 && counts.arrived >= 80 && counts.sharp >= 12,
        "{counts:?}"
    );
    assert!(
        counts.turned_about >= 24 && counts.inside_circle >= 12,
        "{counts:?}"
    );
    assert!(counts.blocked_nose > 500, "{counts:?}");
    assert!(
        counts.slowing_arrived >= 12 && counts.driving_arrived >= 30 && counts.groups_arrived >= 1,
        "{counts:?}"
    );
    assert_eq!(
        hash, RECORDED_TURNING,
        "driving units changed; if that is intended, set RECORDED_TURNING to {hash:#018x}"
    );
}

#[test]
fn moving_the_map_moves_every_driving_unit_by_as_much() {
    let offset = p(-123_457, 98_761);
    let ((here, here_counts), (there, there_counts)) =
        (turning_answers(p(0, 0)), turning_answers(offset));
    // Headings, speeds, statuses, events and counts stay as they are.
    assert_eq!(here.plain, there.plain);
    assert_eq!(here_counts, there_counts);
    let moved = |q: &Point| p(q.x + offset.x, q.y + offset.y);
    assert_eq!(
        here.points.iter().map(moved).collect::<Vec<_>>(),
        there.points
    );
    let moved_exact = |&(x, y): &(i64, i64)| {
        (
            x + i64::from(offset.x) * 1000,
            y + i64::from(offset.y) * 1000,
        )
    };
    assert_eq!(
        here.exact.iter().map(moved_exact).collect::<Vec<_>>(),
        there.exact
    );
}

#[test]
fn the_same_driving_units_built_twice_answer_the_same() {
    assert_eq!(turning_answers(p(0, 0)), turning_answers(p(0, 0)));
}

// --------------------------------------- units that stand firm, and sides

/// What the answers of `sides_answers` must hold for their fingerprint to be
/// worth recording, each count read from the public API. A unit *stands* here
/// if it was told to stand firm, or is at rest and the units that walk at it
/// are of another side. Ticks are counted once for each unit or pair of units
/// that the thing happens to, and places are compared to the millimetre.
#[derive(Default, PartialEq, Eq, Debug)]
struct SidesCounts {
    /// Ticks in which a walker touched or was inside a unit that stands: of
    /// those told to stand firm, and of those of another side.
    touched: [usize; 2],
    /// The furthest that any unit that stands was from where it stood.
    stood_moved: i64,
    /// Of the walkers of weight 100 that are sent dead centre at a unit that
    /// stands, which take none of the avoidance by weight and all of it
    /// against such a unit: the ticks in which they were inside it, and those
    /// that had arrived at the end.
    heavy_inside: [usize; 2],
    heavy_past: [usize; 2],
    /// Walkers that had arrived at the end of the scenes of the hall.
    got_through: usize,
    /// New routes given in the mazes, and the units that arrived.
    new_routes: usize,
    maze_arrived: usize,
    /// Ticks in which a firm unit that was off its home, with no walker near,
    /// did not move; those in which it had the home it had before; and the
    /// ticks from its release until it was home.
    held_off_home: usize,
    kept_home: usize,
    home_after: u32,
    /// Ticks in which a unit told to stand firm on its way home stood, and
    /// in which a unit that was told to and then sent gave way.
    stopped_on_the_way: usize,
    sent_gave_way: usize,
    /// Changes of spot in the pocket: with nobody told, of the unit that is
    /// told in the other run; and in that run, of it and of the others.
    swaps_untold: usize,
    swaps_of_firm: usize,
    swaps_of_others: usize,
    /// Exchanges of homes in a group of nine with nobody told, and homes that
    /// were taken from a unit of the first exchange that was told to stand
    /// firm a tick before it.
    homes_swapped_untold: usize,
    homes_taken_from_firm: usize,
    /// Ticks in which a unit going home and a walker were inside each other,
    /// and ticks in which they went otherwise when the two were of two sides.
    going_home_touched: usize,
    going_home_differed: usize,
    /// Ticks in which a unit at rest moved for a walker of its own side, and
    /// for one of another.
    made_way: usize,
    made_way_for_other: usize,
    /// Ticks in which a unit whose side was changed stood while the walker it
    /// had made way for was within reach, and ticks in which it moved for a
    /// walker of its new side.
    changed_held: usize,
    changed_made_way: usize,
    /// Pairs that overlapped in which only the unit that was put there, or
    /// came to rest later, moved; the furthest that the other moved; and pairs
    /// at rest as long that both moved.
    only_the_newcomer: [usize; 2],
    resident_moved: i64,
    both_moved: usize,
    /// Ticks in which a unit that made room moved within reach of a unit of
    /// another side that will not move for it, and the most they overlapped;
    /// the most with one at rest as long; and how far one that came to rest
    /// later moved to get out of its way.
    clear_ticks: usize,
    clear_depth: i64,
    as_long_depth: i64,
    later_moved: i64,
    /// Ticks in which a unit ringed by six of other sides that it leaves out
    /// moved for a walker of its own side, and how far it moved with six that
    /// it keeps in view.
    ringed_made_way: usize,
    ringed_kept_moved: i64,
    /// Ticks in which two columns on their way were compared with and without
    /// sides, unit-pairs of the two that touched in them, and ticks that
    /// differed.
    on_the_way: usize,
    on_the_way_touched: usize,
    on_the_way_differed: usize,
}

/// A hall 40 cells by 20, with walls four cells thick that reach in from the
/// north and the south and leave a door of ten cells between them.
const HALL: [&str; 20] = [
    "########################################",
    "#..................####................#",
    "#..................####................#",
    "#..................####................#",
    "#..................####................#",
    "#......................................#",
    "#......................................#",
    "#......................................#",
    "#......................................#",
    "#......................................#",
    "#......................................#",
    "#......................................#",
    "#......................................#",
    "#......................................#",
    "#......................................#",
    "#..................####................#",
    "#..................####................#",
    "#..................####................#",
    "#..................####................#",
    "########################################",
];

/// A room 40 cells by 20 with four blocks two cells by three, clear along the
/// middle, where the units of the scenes of one at rest are.
const ROOM: [&str; 20] = [
    "########################################",
    "#......................................#",
    "#......................................#",
    "#......##......................##......#",
    "#......##......................##......#",
    "#......##......................##......#",
    "#......................................#",
    "#......................................#",
    "#......................................#",
    "#......................................#",
    "#......................................#",
    "#......................................#",
    "#......................................#",
    "#......................................#",
    "#......##......................##......#",
    "#......##......................##......#",
    "#......##......................##......#",
    "#......................................#",
    "#......................................#",
    "########################################",
];

/// The ground of a map drawn as text, in cells of `cell` millimetres with its
/// corner at `origin`, shrunk by `radius`: walls are whole cells thick.
fn drawn_ground(rows: &[&str], origin: Point, cell: Coord, radius: Coord) -> NavMesh {
    let map = Map::drawn(rows);
    let mut terrain = Terrain::new(origin, cell, map.width, map.height).unwrap();
    for k in (0..map.blocked.len()).filter(|&k| map.blocked[k]) {
        terrain.set_blocked(k % map.width, k / map.width, true);
    }
    terrain.generate(&Layer::new(radius, radius / 4)).unwrap()
}

/// How far two units of radius `a` and `b` are inside each other.
fn inside(at: Point, there: Point, a: Coord, b: Coord) -> i64 {
    (i64::from(a) + i64::from(b) - dist(at, there)).max(0)
}

/// A crowd on drawn ground, run a tick at a time into the answers.
struct Stage<'a> {
    mesh: &'a NavMesh,
    crowd: Crowd,
    /// For each unit that was sent: it, where to, and the new routes it may
    /// still be given.
    orders: Vec<(AgentId, Location, u32)>,
    events: Vec<Event>,
    ticks: u32,
    new_routes: usize,
}

impl<'a> Stage<'a> {
    fn new(mesh: &'a NavMesh, settings: CrowdSettings) -> Self {
        Self {
            mesh,
            crowd: Crowd::new(settings),
            orders: Vec::new(),
            events: Vec::new(),
            ticks: 0,
            new_routes: 0,
        }
    }

    fn add(&mut self, limits: Kinematics, weight: u16, at: Point, side: u16) -> AgentId {
        let spec = AgentSpec {
            layer: 0,
            limits,
            weight,
        };
        let at = standing(self.mesh, at);
        let id = self.crowd.add(spec, at, Angle::ZERO);
        assert!(self.crowd.set_side(id, side));
        id
    }

    fn at(&self, id: AgentId) -> Point {
        self.crowd.agent(id).unwrap().at.point
    }

    fn status(&self, id: AgentId) -> Option<Status> {
        self.crowd.agent(id).unwrap().status
    }

    /// Sends a unit from where it is, to be given up to `tries` new routes
    /// when it reports `Stalled` or `NeedsRoute`.
    fn send(&mut self, id: AgentId, goal: Point, tries: u32) {
        let goal = standing(self.mesh, goal);
        self.orders.retain(|order| order.0 != id);
        self.orders.push((id, goal, tries));
        assert!(self.route(id, goal));
    }

    /// Plans from the unit's own place, checks the route and gives it.
    fn route(&mut self, id: AgentId, goal: Location) -> bool {
        let from = self.crowd.agent(id).unwrap().at;
        let Some(path) = self.mesh.find_path_between(from, goal) else {
            return false;
        };
        check_path(self.mesh, &path, from.point, goal.point);
        self.crowd.set_route(id, Follow::new(path))
    }

    /// One tick: the events go into the answers with their tick, and at every
    /// tenth tick the place and status of every unit. A unit that reports is
    /// sent again.
    fn step(&mut self, answers: &mut Answers) {
        let mut events = std::mem::take(&mut self.events);
        self.crowd.tick(&[self.mesh], &mut events);
        self.ticks += 1;
        for &event in &events {
            let (kind, id) = match event {
                Event::Corner { agent, .. } => (0, agent.index()),
                Event::Arrived(id) => (1, id.index()),
                Event::Stalled(id) => (2, id.index()),
                Event::NeedsRoute(id) => (3, id.index()),
                Event::GroupArrived(group) => (4, group.index()),
            };
            answers
                .plain
                .extend([i64::from(self.ticks), kind, id as i64]);
            if let Event::Stalled(id) | Event::NeedsRoute(id) = event {
                let order = self.orders.iter_mut().find(|order| order.0 == id);
                if let Some(order) = order.filter(|order| order.2 > 0) {
                    order.2 -= 1;
                    let goal = order.1;
                    self.new_routes += usize::from(self.route(id, goal));
                }
            }
        }
        self.events = events;
        if self.ticks.is_multiple_of(10) {
            self.record(answers);
        }
    }

    fn record(&self, answers: &mut Answers) {
        for (_, view) in self.crowd.agents() {
            answers.location(view.at);
            answers
                .plain
                .push(view.status.map_or(-1, |status| status as i64));
        }
    }
}

/// The three kinds of `turning_kinds` in the hall, in cells of their radius,
/// among units that stand (told to stand firm in one run and on another side
/// than the walkers in the other): two are passed, one dead centre by a walker
/// of weight 100 and one a radius off; two have walkers sent to where they
/// stand, one to its place and one a diameter east of it; and two stand in the
/// door, which six walkers go through.
fn past_units_that_stand(origin: Point, answers: &mut Answers, counts: &mut SidesCounts) {
    for (_, limits) in turning_kinds() {
        let r = limits.radius;
        let mesh = drawn_ground(&HALL, origin, r, r);
        let at = |x: i32, y: i32| p(origin.x + x * r, origin.y + y * r);
        for by_side in [false, true] {
            // Where each unit that stands is, and where each walker starts,
            // where it is sent and what it weighs.
            type Scene = (Vec<(i32, i32)>, Vec<((i32, i32), (i32, i32), u16)>);
            let scenes: [Scene; 2] = [
                (
                    vec![(10, 10), (30, 10), (10, 16), (30, 4)],
                    vec![
                        ((3, 10), (17, 10), 100),
                        ((24, 11), (37, 11), 1),
                        ((3, 16), (10, 16), 1),
                        ((37, 4), (32, 4), 1),
                    ],
                ),
                (
                    vec![(21, 8), (21, 11)],
                    [5, 8]
                        .iter()
                        .flat_map(|&x| [7, 10, 13].map(|y| ((x, y), (x + 28, y), 1)))
                        .collect(),
                ),
            ];
            for (posts, walkers) in scenes {
                let mut stage = Stage::new(&mesh, CrowdSettings::for_radius(r));
                let posts: Vec<(AgentId, Point)> = posts
                    .iter()
                    .map(|&(x, y)| {
                        let id = stage.add(limits, 1, at(x, y), u16::from(by_side));
                        assert!(stage.crowd.set_firm(id, !by_side));
                        (id, stage.at(id))
                    })
                    .collect();
                let walkers: Vec<(AgentId, u16)> = walkers
                    .iter()
                    .map(|&((x, y), (to_x, to_y), weight)| {
                        let id = stage.add(limits, weight, at(x, y), 0);
                        stage.send(id, at(to_x, to_y), 2);
                        (id, weight)
                    })
                    .collect();
                for _ in 0..400 {
                    stage.step(answers);
                    for &(unit, post) in &posts {
                        let here = stage.at(unit);
                        counts.stood_moved = counts.stood_moved.max(dist(here, post));
                        for &(walker, weight) in &walkers {
                            let there = stage.at(walker);
                            let k = usize::from(by_side);
                            // Touching is to within 2 mm of rounding.
                            counts.touched[k] +=
                                usize::from(dist(here, there) <= 2 * i64::from(r) + 2);
                            let into = inside(here, there, r, r);
                            // The heavy walker is sent at the first unit.
                            counts.heavy_inside[k] +=
                                usize::from(weight > 1 && unit == posts[0].0 && into > 0);
                        }
                    }
                }
                stage.record(answers);
                for &(id, weight) in &walkers {
                    let arrived = stage.status(id) == Some(Status::Arrived);
                    counts.got_through += usize::from(arrived);
                    counts.heavy_past[usize::from(by_side)] += usize::from(arrived && weight > 1);
                }
            }
        }
    }
}

/// Units 1 m across on two sides in a maze of 22 m by 14 m made from `seed`:
/// 24 are sent from one cell to another, and up to three times again when they
/// report, and 8 stand, one of each side of those told to stand firm.
fn cross_a_maze(seed: u64, origin: Point, answers: &mut Answers, counts: &mut SidesCounts) {
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
    let map = Map::random(&mut rng, 22, 14, 12).moved_to(origin);
    let mesh = map.terrain().generate(&Layer::new(500, 250)).unwrap();
    let mut spots: Vec<Point> = (0..map.blocked.len())
        .filter(|&cell| !map.blocked[cell])
        .map(|cell| map.centre(cell))
        .filter(|&centre| mesh.nearest(centre, 0).is_some_and(|at| at.point == centre))
        .collect();
    let mut stage = Stage::new(&mesh, CrowdSettings::default());
    let mut goals = spots.clone();
    let mut take = |spots: &mut Vec<Point>| spots.swap_remove(rng.below(spots.len()));
    let mut firm = Vec::new();
    for k in 0..32_u16 {
        let start = take(&mut spots);
        let id = stage.add(typical_limits(), 1, start, 1 + k % 2);
        if k < 2 {
            assert!(stage.crowd.set_firm(id, true));
            firm.push((id, start));
        }
        if k >= 8 {
            let goal = take(&mut goals);
            let from = stage.crowd.agent(id).unwrap().at;
            let to = standing(&mesh, goal);
            // A cell that the maze shuts off is not sent to.
            if mesh.find_path_between(from, to).is_some() {
                stage.send(id, goal, 3);
            } else {
                answers.plain.push(-1);
            }
        }
    }
    for _ in 0..600 {
        stage.step(answers);
        for &(unit, post) in &firm {
            counts.stood_moved = counts.stood_moved.max(dist(stage.at(unit), post));
        }
    }
    stage.record(answers);
    counts.new_routes += stage.new_routes;
    counts.maze_arrived += stage
        .crowd
        .agents()
        .filter(|(_, view)| view.status == Some(Status::Arrived))
        .count();
}

/// A firm unit off its place, that has made way for a walker: told to stand
/// there, then released, told again on its way home, and released to go home.
fn hold_and_release(origin: Point, answers: &mut Answers, counts: &mut SidesCounts) {
    let mesh = drawn_ground(&ROOM, origin, M, 500);
    let at = |x: Coord, y: Coord| p(origin.x + x, origin.y + y);
    let home = at(20 * M, 10 * M);
    let mut stage = Stage::new(&mesh, CrowdSettings::default());
    let unit = stage.add(typical_limits(), 1, home, 0);
    let walker = stage.add(typical_limits(), 1, at(6 * M, 10 * M), 0);
    stage.send(walker, at(36 * M, 10 * M), 0);
    // Until it has made way, and stands off its place.
    for tick in 0.. {
        assert!(tick < 300, "the unit does not stand off its place");
        stage.step(answers);
        let view = stage.crowd.agent(unit).unwrap();
        if view.speed == 0 && dist(view.at.point, home) > 600 {
            break;
        }
    }
    assert!(stage.crowd.set_firm(unit, true));
    let held = stage.at(unit);
    for _ in 0..300 {
        stage.step(answers);
        counts.stood_moved = counts.stood_moved.max(dist(stage.at(unit), held));
        let quiet = stage.status(walker) != Some(Status::Moving)
            || dist(stage.at(walker), stage.at(unit)) > 4_000;
        counts.held_off_home += usize::from(quiet && stage.at(unit) == held);
        counts.kept_home += usize::from(stage.crowd.home(unit) == Some(home));
    }
    // Released, it sets off for home, and part way it is told to stand again.
    assert!(stage.crowd.set_firm(unit, false));
    for _ in 0..300 {
        stage.step(answers);
        if dist(stage.at(unit), home) < dist(held, home) - 200 {
            break;
        }
    }
    assert!(stage.crowd.set_firm(unit, true));
    for tick in 0..100 {
        let before = stage.at(unit);
        stage.step(answers);
        // After it has braked.
        counts.stopped_on_the_way +=
            usize::from(tick >= 20 && stage.at(unit) == before && dist(stage.at(unit), home) > 300);
    }
    assert!(stage.crowd.set_firm(unit, false));
    counts.home_after = u32::MAX;
    for tick in 1..=300 {
        stage.step(answers);
        if dist(stage.at(unit), home) <= 100 {
            counts.home_after = tick;
            break;
        }
    }
    stage.record(answers);
}

/// A unit told to stand firm and sent, against a walker nearly head on: it
/// goes as any unit does, and stands firm where it arrives, against the walker
/// sent back through it.
fn sent_and_stands_again(origin: Point, answers: &mut Answers, counts: &mut SidesCounts) {
    let mesh = drawn_ground(&ROOM, origin, M, 500);
    let at = |x: Coord, y: Coord| p(origin.x + x, origin.y + y);
    let mut stage = Stage::new(&mesh, CrowdSettings::default());
    let unit = stage.add(typical_limits(), 1, at(10 * M, 10 * M), 0);
    let other = stage.add(typical_limits(), 1, at(30 * M, 10 * M + 400), 0);
    assert!(stage.crowd.set_firm(unit, true));
    stage.send(unit, at(30 * M, 10 * M), 0);
    stage.send(other, at(10 * M, 10 * M + 400), 0);
    for _ in 0..200 {
        stage.step(answers);
        counts.sent_gave_way += usize::from(
            stage.status(unit) == Some(Status::Moving) && stage.at(unit).y != origin.y + 10 * M,
        );
    }
    assert_eq!(stage.status(unit), Some(Status::Arrived));
    let post = stage.at(unit);
    stage.send(other, p(origin.x + 38 * M, post.y), 0);
    for _ in 0..200 {
        stage.step(answers);
        counts.stood_moved = counts.stood_moved.max(dist(stage.at(unit), post));
    }
    stage.record(answers);
}

/// The nine units of the pocket of `firm`: eight stand on the spots of a
/// lattice and the ninth, 6 m below, has the middle for its spot, which the
/// others close in, so that it swaps spots with a mate. Returns every change of
/// spot, as the unit that changed, and the furthest that a unit told to stand
/// firm was from where it was.
fn pocket_of_spots(origin: Point, firm: &[usize], answers: &mut Answers) -> (Vec<usize>, i64) {
    let mesh = drawn_ground(&ROOM, origin, M, 500);
    let heart = p(origin.x + 20 * M, origin.y + 10 * M);
    let mut settings = CrowdSettings {
        spot_swap_after: 20,
        ..CrowdSettings::default()
    };
    settings.follow.corner_reach = 3500;
    let mut stage = Stage::new(&mesh, settings);
    let spots: Vec<Point> = [(0, 0), (-1, -1), (0, -1), (1, -1), (-1, 0)]
        .into_iter()
        .chain([(1, 0), (-1, 1), (0, 1), (1, 1)])
        .map(|(x, y)| p(heart.x + 1100 * x, heart.y + 1100 * y))
        .collect();
    let mut starts = spots.clone();
    starts[0] = p(heart.x, heart.y - 6 * M);
    let ids: Vec<AgentId> = starts
        .iter()
        .map(|&at| stage.add(typical_limits(), 1, at, 0))
        .collect();
    let route = mesh.find_path_toward(starts[0], heart, 500).unwrap();
    check_path(&mesh, &route, starts[0], heart);
    let places: Vec<Location> = spots.iter().map(|&spot| standing(&mesh, spot)).collect();
    stage
        .crowd
        .move_group(&[&mesh], &ids, route, &places)
        .unwrap();
    for &k in firm {
        assert!(stage.crowd.set_firm(ids[k], true));
    }
    let (mut changed, mut moved) = (Vec::new(), 0);
    for _ in 0..300 {
        let held: Vec<Option<Location>> = ids.iter().map(|&id| stage.crowd.spot(id)).collect();
        stage.step(answers);
        for (k, &id) in ids.iter().enumerate() {
            let now = stage.crowd.spot(id);
            if let Some(spot) = now.filter(|_| now != held[k]) {
                changed.push(k);
                answers.location(spot);
            }
        }
        for &k in firm {
            moved = moved.max(dist(stage.at(ids[k]), starts[k]));
        }
    }
    stage.record(answers);
    (changed, moved)
}

/// Nine units sent across the room as one group. After they have all arrived,
/// some of them, pushed off their spots and walled in, swap homes. With `told`,
/// that unit is told to stand firm from that tick. Returns every exchange of
/// homes, as the tick and the two units, and the changes of home of the unit
/// that was told, from when it was told.
fn swaps_of_homes(
    origin: Point,
    told: Option<(usize, u32)>,
    answers: &mut Answers,
) -> (Vec<(u32, usize, usize)>, usize) {
    let mesh = drawn_ground(&ROOM, origin, M, 500);
    let mut rng = Rng(14_u64.wrapping_mul(0x9E37_79B9_7F4A_7C15));
    let mut stage = Stage::new(&mesh, CrowdSettings::default());
    let ids: Vec<AgentId> = (0..9)
        .map(|_| {
            let x = origin.x + 2 * M + rng.below(4000) as Coord;
            let y = origin.y + 7 * M + rng.below(6000) as Coord;
            stage.add(typical_limits(), 1, p(x, y), 0)
        })
        .collect();
    let goal = p(
        origin.x + 13 * M + rng.below(3000) as Coord,
        origin.y + 10 * M,
    );
    let from = stage.crowd.agent(ids[0]).unwrap().at;
    let route = mesh.find_path_toward(from.point, goal, 500).unwrap();
    check_path(&mesh, &route, from.point, goal);
    let spots = mesh.spots_round(from, goal, ids.len(), 1100);
    let here: Vec<Point> = ids.iter().map(|&id| stage.at(id)).collect();
    let there: Vec<Point> = spots.iter().map(|spot| spot.point).collect();
    let mine: Vec<Location> = assign(&here, &there).iter().map(|&k| spots[k]).collect();
    stage
        .crowd
        .move_group(&[&mesh], &ids, route, &mine)
        .unwrap();
    let (mut exchanges, mut taken) = (Vec::new(), 0);
    for tick in 0..300 {
        if let Some((unit, _)) = told.filter(|&(_, from_tick)| from_tick == tick) {
            assert!(stage.crowd.set_firm(ids[unit], true));
        }
        let homes: Vec<Option<Point>> = ids.iter().map(|&id| stage.crowd.home(id)).collect();
        stage.step(answers);
        let now: Vec<Option<Point>> = ids.iter().map(|&id| stage.crowd.home(id)).collect();
        for i in 0..ids.len() {
            for j in i + 1..ids.len() {
                if homes[i] != homes[j] && now[i] == homes[j] && now[j] == homes[i] {
                    exchanges.push((tick, i, j));
                }
            }
        }
        if let Some((unit, _)) = told.filter(|&(_, from_tick)| from_tick <= tick) {
            taken += usize::from(now[unit] != homes[unit]);
        }
    }
    stage.record(answers);
    (exchanges, taken)
}

/// A unit of side 1 that has made way, on its way home, and a walker that is
/// put into it and sent on: of side 1, and then of side 2. Both are on their
/// way, so the two runs are one.
fn meeting_on_the_way_home(origin: Point, answers: &mut Answers, counts: &mut SidesCounts) {
    let mesh = drawn_ground(&ROOM, origin, M, 500);
    let at = |x: Coord, y: Coord| p(origin.x + x, origin.y + y);
    let home = at(20 * M, 10 * M);
    let run = |side: u16, answers: &mut Answers| {
        let mut stage = Stage::new(&mesh, CrowdSettings::default());
        let unit = stage.add(typical_limits(), 1, home, 1);
        let first = stage.add(typical_limits(), 1, at(6 * M, 10 * M), 1);
        stage.send(first, at(36 * M, 10 * M), 0);
        // Until it has made way and stands, and then sets off for home.
        for stood in [true, false] {
            let held = stage.at(unit);
            for tick in 0.. {
                assert!(tick < 300, "the unit does not make way and go home");
                stage.step(answers);
                let view = stage.crowd.agent(unit).unwrap();
                if stood && view.speed == 0 && dist(view.at.point, home) > 600 {
                    break;
                }
                if !stood && view.at.point != held {
                    break;
                }
            }
        }
        let here = stage.at(unit);
        let second = stage.add(typical_limits(), 1, p(here.x - 600, here.y), side);
        stage.send(second, p(origin.x + 30 * M, here.y), 0);
        let places: Vec<(Point, Point)> = (0..40)
            .map(|_| {
                stage.step(answers);
                (stage.at(unit), stage.at(second))
            })
            .collect();
        stage.record(answers);
        places
    };
    let same = run(1, &mut Answers::default());
    let other = run(2, answers);
    counts.going_home_touched += other
        .iter()
        .filter(|&&(a, b)| dist(a, b) < 1_000 && dist(a, home) > 100)
        .count();
    counts.going_home_differed += same.iter().zip(&other).filter(|(a, b)| a != b).count();
}

/// Six places round a unit, 1400 to 1600 mm from it.
const RING: [(Coord, Coord); 6] = [
    (800, 1386),
    (-800, 1386),
    (0, 1600),
    (800, -1386),
    (-800, -1386),
    (0, -1600),
];

/// What `passed_at_rest` saw.
struct AtRest {
    /// Ticks in which the unit at rest moved.
    moved_ticks: usize,
    /// The furthest it was from its place, and where it then was.
    furthest: i64,
    aside: Point,
    /// The furthest the third was from where it was added.
    third_moved: i64,
    /// Ticks in which the unit moved while the third was within reach, and the
    /// most the two were inside each other.
    near_ticks: usize,
    depth: i64,
}

/// Who is round a unit at rest, and how long.
struct Company {
    /// The side of the unit and of the walker that is sent at it.
    sides: (u16, u16),
    /// A third unit, of side 2: where it is, and whether it is firm.
    third: Option<(Point, bool)>,
    /// Six units of side 2 on `RING` about it.
    ring: bool,
    /// The ticks by which the third and the six have been at rest longer than
    /// the unit: that many less, below 0.
    longer: i32,
}

/// A unit at rest at (20 m, 10 m), and a walker sent through it from the left.
fn passed_at_rest(origin: Point, company: &Company, answers: &mut Answers) -> AtRest {
    let mesh = drawn_ground(&ROOM, origin, M, 500);
    let at = |x: Coord, y: Coord| p(origin.x + x, origin.y + y);
    let home = at(20 * M, 10 * M);
    let mut stage = Stage::new(&mesh, CrowdSettings::default());
    let add_others = |stage: &mut Stage| {
        let third = company.third.map(|(there, firm)| {
            let id = stage.add(typical_limits(), 1, there, 2);
            assert!(stage.crowd.set_firm(id, firm));
            (id, there)
        });
        if company.ring {
            for (dx, dy) in RING {
                stage.add(typical_limits(), 1, p(home.x + dx, home.y + dy), 2);
            }
        }
        third
    };
    let early = (company.longer > 0).then(|| add_others(&mut stage));
    for _ in 0..company.longer {
        stage.step(answers);
    }
    let unit = stage.add(typical_limits(), 1, home, company.sides.0);
    for _ in company.longer..0 {
        stage.step(answers);
    }
    let third = early.unwrap_or_else(|| add_others(&mut stage));
    let walker = stage.add(typical_limits(), 1, at(6 * M, 10 * M), company.sides.1);
    stage.send(walker, at(36 * M, 10 * M), 0);
    let mut seen = AtRest {
        moved_ticks: 0,
        furthest: 0,
        aside: home,
        third_moved: 0,
        near_ticks: 0,
        depth: 0,
    };
    for _ in 0..300 {
        let before = stage.at(unit);
        stage.step(answers);
        let here = stage.at(unit);
        let moved = here != before;
        seen.moved_ticks += usize::from(moved);
        if dist(here, home) > seen.furthest {
            (seen.furthest, seen.aside) = (dist(here, home), here);
        }
        if let Some((third, post)) = third {
            let there = stage.at(third);
            seen.third_moved = seen.third_moved.max(dist(there, post));
            seen.near_ticks += usize::from(moved && dist(here, there) <= 8_000);
            seen.depth = seen.depth.max(inside(here, there, 500, 500));
        }
    }
    stage.record(answers);
    seen
}

/// A unit at rest and walkers of its own side and of another; one that will
/// not move for it beside the place it steps to; and six of another side round
/// it.
fn rest_among_sides(origin: Point, answers: &mut Answers, counts: &mut SidesCounts) {
    let company = |sides, third, ring, longer| Company {
        sides,
        third,
        ring,
        longer,
    };
    let own = passed_at_rest(origin, &company((3, 3), None, false, 0), answers);
    let other = passed_at_rest(origin, &company((3, 4), None, false, 0), answers);
    counts.made_way += own.moved_ticks;
    counts.made_way_for_other += other.moved_ticks;

    // The third stands where the unit steps to with nobody about: at rest one
    // tick longer than it, or firm and at rest for less.
    for (longer, firm) in [(1, false), (-10, true)] {
        let third = Some((own.aside, firm));
        let seen = passed_at_rest(origin, &company((1, 1), third, false, longer), answers);
        counts.clear_ticks += seen.near_ticks;
        counts.clear_depth = counts.clear_depth.max(seen.depth);
        counts.stood_moved = counts.stood_moved.max(seen.third_moved);
    }
    // At rest as long, neither keeps the other in view; at rest for less, the
    // third keeps the unit in view and gets out of its way.
    let third = Some((own.aside, false));
    counts.as_long_depth = passed_at_rest(origin, &company((1, 1), third, false, 0), answers).depth;
    let later = passed_at_rest(origin, &company((1, 1), third, false, -10), answers);
    counts.later_moved = later.third_moved;

    // Six of another side round it, left out: at rest as long, and at rest for
    // less. And kept in view, at rest longer.
    for longer in [0, -10] {
        let seen = passed_at_rest(origin, &company((1, 1), None, true, longer), answers);
        counts.ringed_made_way += seen.moved_ticks;
    }
    let kept = passed_at_rest(origin, &company((1, 1), None, true, 1), answers);
    counts.ringed_kept_moved = kept.furthest;
}

/// A unit at rest whose side is changed: it stops making way for a walker of
/// the side it was on, and starts to for one of its new side.
fn side_changed_at_rest(origin: Point, answers: &mut Answers, counts: &mut SidesCounts) {
    let mesh = drawn_ground(&ROOM, origin, M, 500);
    let at = |x: Coord, y: Coord| p(origin.x + x, origin.y + y);
    let home = at(20 * M, 10 * M);
    let mut stage = Stage::new(&mesh, CrowdSettings::default());
    let unit = stage.add(typical_limits(), 1, home, 3);
    let walker = stage.add(typical_limits(), 1, at(6 * M, 10 * M), 3);
    stage.send(walker, at(36 * M, 10 * M), 0);
    for tick in 0.. {
        assert!(tick < 300, "the walker does not come near");
        stage.step(answers);
        if dist(stage.at(walker), home) < 9_000 {
            break;
        }
    }
    assert_eq!(stage.at(unit), home, "it has made way already");
    assert!(stage.crowd.set_side(unit, 4));
    for _ in 0..300 {
        stage.step(answers);
        counts.changed_held +=
            usize::from(dist(stage.at(walker), home) <= 8_000 && stage.at(unit) == home);
    }
    assert!(stage.crowd.set_side(unit, 3));
    stage.send(walker, at(6 * M, 10 * M), 0);
    for _ in 0..300 {
        let before = stage.at(unit);
        stage.step(answers);
        counts.changed_made_way += usize::from(stage.at(unit) != before);
    }
    stage.record(answers);
}

/// Two units 1 m across put 400 mm into each other. By `place`, the one that
/// has been at rest longer, on the other, told to stand firm or on two sides;
/// and added so, on two sides or firm, one after the other or together.
fn put_on_each_other(origin: Point, answers: &mut Answers, counts: &mut SidesCounts) {
    let mesh = drawn_ground(&ROOM, origin, M, 500);
    let at = |x: Coord, y: Coord| p(origin.x + x, origin.y + y);
    let (there, put) = (at(20 * M + 600, 10 * M), at(20 * M, 10 * M));
    for by_side in [false, true] {
        let mut stage = Stage::new(&mesh, CrowdSettings::default());
        let a = stage.add(typical_limits(), 1, at(10 * M, 10 * M), 1);
        assert!(stage.crowd.set_firm(a, !by_side));
        for _ in 0..10 {
            stage.step(answers);
        }
        let b = stage.add(typical_limits(), 1, there, 1 + u16::from(by_side));
        assert!(stage.crowd.set_firm(b, !by_side));
        for _ in 0..10 {
            stage.step(answers);
        }
        assert!(stage.crowd.place(a, standing(&mesh, put)));
        for tick in 1..=100 {
            stage.step(answers);
            counts.resident_moved = counts.resident_moved.max(dist(stage.at(b), there));
            if tick == 15 {
                counts.only_the_newcomer[usize::from(by_side)] +=
                    usize::from(stage.at(b) == there && dist(stage.at(a), put) >= 399);
            }
        }
        stage.record(answers);
    }
    // (later, firm, weights)
    let added = [
        (10, false, (1, 1)),
        (10, false, (1, 100)),
        (10, true, (1, 100)),
        (0, false, (1, 1)),
        (0, true, (3, 1)),
    ];
    for (later, firm, weights) in added {
        let mut stage = Stage::new(&mesh, CrowdSettings::default());
        let a = stage.add(typical_limits(), weights.0, put, 1);
        assert!(stage.crowd.set_firm(a, firm));
        for _ in 0..later {
            stage.step(answers);
        }
        let b = stage.add(typical_limits(), weights.1, there, 1 + u16::from(!firm));
        assert!(stage.crowd.set_firm(b, firm));
        // Before either goes home.
        for _ in 0..15 {
            stage.step(answers);
        }
        let (from_a, from_b) = (dist(stage.at(a), put), dist(stage.at(b), there));
        if later > 0 {
            counts.only_the_newcomer[usize::from(!firm)] +=
                usize::from(from_a == 0 && from_b >= 399);
            counts.resident_moved = counts.resident_moved.max(from_a);
        } else {
            counts.both_moved += usize::from(from_a > 0 && from_b > 0);
        }
        stage.record(answers);
    }
}

/// Two columns of twelve that walk through the door of the hall at each other,
/// three of each weighing 100, once with no sides and once on two: the same run
/// while all are on their way.
fn cross_on_the_way(origin: Point, answers: &mut Answers, counts: &mut SidesCounts) {
    let r = 500;
    let mesh = drawn_ground(&HALL, origin, r, r);
    let at = |x: i32, y: i32| p(origin.x + x * r, origin.y + y * r);
    let columns = |sides: [u16; 2]| {
        let mut stage = Stage::new(&mesh, CrowdSettings::default());
        let ids: Vec<AgentId> = [(0, 3, 29), (1, 31, 5)]
            .into_iter()
            .flat_map(|(column, x, to)| [0, 1, 2].map(|deep| (column, x, to, deep)))
            .flat_map(|(column, x, to, deep)| {
                [7, 9, 11, 13].map(|y| (column, x + 3 * deep, to + 3 * deep, y))
            })
            .map(|(column, x, to, y)| {
                let weight = if y == 9 { 100 } else { 1 };
                let id = stage.add(typical_limits(), weight, at(x, y), sides[column]);
                stage.send(id, at(to, y), 0);
                id
            })
            .collect();
        (stage, ids)
    };
    let (mut one, ids) = columns([0, 0]);
    let (mut two, _) = columns([1, 2]);
    while ids.iter().all(|&id| two.status(id) == Some(Status::Moving)) {
        assert!(two.ticks < 600, "nobody stops");
        one.step(&mut Answers::default());
        two.step(answers);
        counts.on_the_way += 1;
        let differs = ids.iter().any(|&id| one.at(id) != two.at(id));
        counts.on_the_way_differed += usize::from(differs);
        for &a in &ids[..12] {
            for &b in &ids[12..] {
                counts.on_the_way_touched += usize::from(dist(two.at(a), two.at(b)) <= 1_002);
            }
        }
    }
    two.record(answers);
}

/// What units that stand firm and units on sides do, on a hall, a room and two
/// mazes, all with walls, with the corner of each at `origin`: walkers that
/// pass units that stand and go through a door they stand in; a crowd of two
/// sides across the mazes; a firm unit held, released, sent and put; a pocket
/// of spots and a group that swaps homes; units at rest among walkers and units
/// of their own side and of others; and units of two sides on their way. What
/// is asked and what is answered does not depend on `origin`, except by being
/// moved by it.
fn sides_answers(origin: Point) -> (Answers, SidesCounts) {
    let mut answers = Answers::default();
    let mut counts = SidesCounts::default();
    past_units_that_stand(origin, &mut answers, &mut counts);
    for seed in 1..=2 {
        cross_a_maze(seed, origin, &mut answers, &mut counts);
    }
    hold_and_release(origin, &mut answers, &mut counts);
    sent_and_stands_again(origin, &mut answers, &mut counts);
    let (untold, _) = pocket_of_spots(origin, &[], &mut answers);
    let (told, moved) = pocket_of_spots(origin, &[2], &mut answers);
    counts.stood_moved = counts.stood_moved.max(moved);
    counts.swaps_untold = untold.iter().filter(|&&k| k == 2).count();
    counts.swaps_of_firm = told.iter().filter(|&&k| k == 2).count();
    counts.swaps_of_others = told.iter().filter(|&&k| k != 2).count();
    // Each of the two units of the first exchange of homes, told in turn.
    let (exchanges, _) = swaps_of_homes(origin, None, &mut answers);
    counts.homes_swapped_untold = exchanges.len();
    if let Some(&(tick, i, j)) = exchanges.first() {
        for unit in [i, j] {
            let told = Some((unit, tick));
            counts.homes_taken_from_firm += swaps_of_homes(origin, told, &mut answers).1;
        }
    }
    rest_among_sides(origin, &mut answers, &mut counts);
    side_changed_at_rest(origin, &mut answers, &mut counts);
    meeting_on_the_way_home(origin, &mut answers, &mut counts);
    put_on_each_other(origin, &mut answers, &mut counts);
    cross_on_the_way(origin, &mut answers, &mut counts);
    (answers, counts)
}

/// The fingerprint of the answers above, with the maps at the origin. Like the
/// others, it must come out the same on every platform, and changes only when
/// what a crowd does with units that stand firm or are on sides is meant to
/// change.
const RECORDED_SIDES: u64 = 0xe615_acb0_d4b6_d9e1;

#[test]
fn units_that_stand_and_units_on_sides_match_the_recorded_fingerprint() {
    let (answers, counts) = sides_answers(p(0, 0));
    // FNV-1a over every number of every answer.
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    let mut mix = |value: i64| {
        for byte in value.to_le_bytes() {
            hash = (hash ^ u64::from(byte)).wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    answers.plain.iter().for_each(|&n| mix(n));
    answers.points.iter().for_each(|q| {
        mix(q.x.into());
        mix(q.y.into());
    });
    // The answers must be worth fingerprinting. Where a figure is the point it
    // is exact; elsewhere the bound leaves room round what was measured, which
    // is in the comment.
    assert!(answers.plain.len() > 20_000, "{}", answers.plain.len());
    // Walkers touch and overlap units that stand (1866 ticks firm and as many
    // of another side), which move for none of it, and the heavy walkers get
    // past them (3 of 3, inside them for 66 ticks), as 42 of 60 walkers do.
    assert!(
        counts.touched[0] > 1_500 && counts.touched[1] > 1_500 && counts.stood_moved == 0,
        "{counts:?}"
    );
    assert!(
        counts.heavy_inside.iter().all(|&n| n > 0 && n < 200),
        "{counts:?}"
    );
    assert!(
        counts.heavy_past == [3, 3] && counts.got_through >= 36,
        "{counts:?}"
    );
    // The mixed crowd: 44 new routes, and 36 units arrive.
    assert!(
        counts.new_routes > 30 && counts.maze_arrived >= 33,
        "{counts:?}"
    );
    // A firm unit off its home holds for 279 ticks of quiet of the 300, keeps
    // its home in all, stops on its way there for 80 ticks, and is home 32
    // ticks after its release. Sent, it gives way for 38 ticks.
    assert!(
        counts.held_off_home > 200 && counts.kept_home == 300 && counts.home_after < 100,
        "{counts:?}"
    );
    assert!(
        counts.stopped_on_the_way > 50 && counts.sent_gave_way > 20,
        "{counts:?}"
    );
    // No firm mate is taken: the unit swaps once untold, others twice with it
    // told, and three homes are exchanged with nobody told.
    assert!(
        counts.swaps_untold > 0 && counts.swaps_of_firm == 0 && counts.swaps_of_others > 0,
        "{counts:?}"
    );
    assert!(
        counts.homes_swapped_untold > 0 && counts.homes_taken_from_firm == 0,
        "{counts:?}"
    );
    // A unit going home and a walker of another side are inside each other for
    // 9 ticks, and go as two of one side do.
    assert!(
        counts.going_home_touched > 0 && counts.going_home_differed == 0,
        "{counts:?}"
    );
    // A unit at rest moves in 49 ticks for its own side and in none for
    // another. Its side changed, it holds for 72 ticks and then makes way in
    // 44.
    assert!(
        counts.made_way > 30 && counts.made_way_for_other == 0,
        "{counts:?}"
    );
    assert!(
        counts.changed_held > 50 && counts.changed_made_way > 30,
        "{counts:?}"
    );
    // Of two that stand to each other, only the newcomer moves: put there, or
    // come later (2 pairs both firm, 3 of two sides). At rest as long, both
    // move (2 pairs).
    assert!(
        counts.only_the_newcomer == [2, 3] && counts.resident_moved == 0,
        "{counts:?}"
    );
    assert!(counts.both_moved == 2, "{counts:?}");
    // A unit that makes room keeps clear of one that will not move for it, 136
    // ticks of moving within reach of it; it steps 32 mm into one at rest as
    // long, and one that came to rest later moves 1375 mm out of its way.
    assert!(
        counts.clear_ticks > 100 && counts.clear_depth == 0,
        "{counts:?}"
    );
    assert!(
        counts.as_long_depth > 0 && counts.later_moved > 1_000,
        "{counts:?}"
    );
    // Ringed by six it leaves out, it makes way in 144 ticks; by six it keeps
    // in view, it stays.
    assert!(
        counts.ringed_made_way > 100 && counts.ringed_kept_moved == 0,
        "{counts:?}"
    );
    // Columns on their way are compared for 70 ticks, in which units of the
    // two touch 42 times, and differ in none.
    assert!(
        counts.on_the_way > 50 && counts.on_the_way_touched > 0,
        "{counts:?}"
    );
    assert!(counts.on_the_way_differed == 0, "{counts:?}");
    assert_eq!(
        hash, RECORDED_SIDES,
        "units that stand or sides changed; if that is intended, set RECORDED_SIDES to {hash:#018x}"
    );
}

#[test]
fn moving_the_map_moves_every_unit_that_stands_by_as_much() {
    let offset = p(-123_457, 98_761);
    let ((here, here_counts), (there, there_counts)) =
        (sides_answers(p(0, 0)), sides_answers(offset));
    // Statuses, events and counts stay as they are.
    assert_eq!(here.plain, there.plain);
    assert_eq!(here_counts, there_counts);
    let moved = |q: &Point| p(q.x + offset.x, q.y + offset.y);
    assert_eq!(
        here.points.iter().map(moved).collect::<Vec<_>>(),
        there.points
    );
}

#[test]
fn the_same_units_that_stand_built_twice_answer_the_same() {
    assert_eq!(sides_answers(p(0, 0)), sides_answers(p(0, 0)));
}

// ------------------------------------------------ orders with `for_groups`

/// The most ticks of a scene of `orders_answers`. None may get this far.
const MOST_ORDER_TICKS: u32 = 4_000;

/// A scene is at rest when no unit has changed place, and nothing has been
/// said, for this many ticks in a row: more than the 400 that a unit which
/// stands still can wait, `wait_ticks` and `stall_ticks`, before it reports.
const ORDERS_AT_REST: u32 = 500;

/// What the answers of `orders_answers` must hold for their fingerprint to be
/// worth recording, each count read from the public API. A unit *arrives
/// beside* where it says `Arrived` further than `follow.arrive_reach` from its
/// place: its spot, for a member of a group, and the point it was sent to, for
/// one that is in no group.
#[derive(Default, PartialEq, Eq, Debug)]
struct OrderCounts {
    /// Units that arrive beside: in the group on open ground, among the units
    /// sent one by one, and in the group sent onto units that stand.
    beside: [usize; 3],
    /// Units that have arrived at the end, in each of the three, and in the
    /// group whose way a wall cuts.
    arrived: [usize; 4],
    /// Groups that are done, of the three.
    done: usize,
    /// Changes of a member's spot, in the group on open ground and in the one
    /// sent onto units that stand.
    swaps: [usize; 2],
    /// Members of the group on open ground that report `Stalled` in a crowd
    /// with `wait_ticks` 0, and do not with it, both with no retries and no
    /// arriving beside early, either of which can take the place of a report.
    waited: usize,
    /// Spots on a unit that stands, and the places that were refused as taken.
    spots_on_a_unit: usize,
    refused: usize,
    /// The furthest that any unit that stands was from where it stood.
    stood_moved: i64,
    /// Places asked of `taken`: those taken, and those not.
    taken: [usize; 2],
    /// In the group whose way a wall cuts: the members that report
    /// `NeedsRoute` or `Stalled` just after it in a crowd with `retries` 0,
    /// and the reports of the crowd with `for_groups`, to the end.
    lost: usize,
    reports: usize,
    /// The most of its members without a route after one of those ticks, with
    /// `retry_cap` as `for_groups` has it and with 0. Where they have reported
    /// nothing, they wait for their turn.
    queued: [usize; 2],
}

/// Ground of one rectangle, its corners in metres from `origin`.
fn open_ground(origin: Point, x0: i32, y0: i32, x1: i32, y1: i32) -> NavMesh {
    let corners = rect(x0, y0, x1, y1).map(|q| p(origin.x + q.x, origin.y + q.y));
    NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]]).unwrap()
}

/// Adds `count` units of `limits` on `side` in a block `columns` wide whose
/// middle is at `middle`, `apart` between centres.
fn block_of(
    stage: &mut Stage,
    limits: Kinematics,
    count: usize,
    columns: usize,
    middle: Point,
    apart: Coord,
    side: u16,
) -> Vec<AgentId> {
    let rows = count.div_ceil(columns);
    let along = |k: usize, of: usize| (2 * k as Coord - (of as Coord - 1)) * apart / 2;
    (0..count)
        .map(|k| {
            let x = middle.x + along(k % columns, columns);
            let y = middle.y + along(k / columns, rows);
            stage.add(limits, 1, p(x, y), side)
        })
        .collect()
}

/// Sends `units` as one group to `goal`, as a game does, with a spot for each
/// `spacing` apart, only on places that `keep` takes. It puts the spots that
/// the units have in the answers, and gives them back.
fn send_as_group(
    stage: &mut Stage,
    units: &[AgentId],
    goal: Point,
    spacing: Coord,
    answers: &mut Answers,
    mut keep: impl FnMut(&Crowd, Location) -> bool,
) -> Vec<Location> {
    let first = stage.crowd.agent(units[0]).unwrap().at;
    let route = stage.mesh.find_path_toward(first.point, goal, 500).unwrap();
    let spots = stage
        .mesh
        .spots_round_where(first, goal, units.len(), spacing, |place| {
            keep(&stage.crowd, place)
        });
    assert_eq!(spots.len(), units.len(), "a spot for each");
    let here: Vec<Point> = units.iter().map(|&id| stage.at(id)).collect();
    let there: Vec<Point> = spots.iter().map(|spot| spot.point).collect();
    let mine: Vec<Location> = assign(&here, &there).iter().map(|&k| spots[k]).collect();
    stage
        .crowd
        .move_group(&[stage.mesh], units, route, &mine)
        .unwrap();
    mine.iter().for_each(|&spot| answers.location(spot));
    mine
}

/// What `run_to_rest` counted.
#[derive(Default)]
struct Rested {
    /// Units that arrived beside.
    beside: usize,
    /// Changes of a spot.
    swaps: usize,
    /// Members that reported `Stalled`.
    stalled: Vec<AgentId>,
    done: usize,
}

/// Runs `stage` until it is at rest. `group` are the members that are sent as
/// one; every other unit that was sent was sent to a point of its own. A member
/// that reports is given a route to its spot, up to 5 times, and a unit in no
/// group is sent again as `Stage::step` does. A unit arrives beside where it
/// says `Arrived` further than `arrive_reach` from its place. Each change of a
/// spot goes into the answers.
fn run_to_rest(
    stage: &mut Stage,
    group: &[AgentId],
    arrive_reach: Coord,
    answers: &mut Answers,
) -> Rested {
    let mut rested = Rested::default();
    let mut given = vec![0; group.len()];
    let mut still = 0;
    let mut was: Vec<Point> = stage.crowd.agents().map(|(_, u)| u.at.point).collect();
    while still < ORDERS_AT_REST {
        assert!(stage.ticks < MOST_ORDER_TICKS, "not at rest");
        let spots: Vec<Option<Location>> = group.iter().map(|&id| stage.crowd.spot(id)).collect();
        stage.step(answers);
        for (&id, &spot) in group.iter().zip(&spots) {
            if let (Some(old), Some(new)) = (spot, stage.crowd.spot(id))
                && old != new
            {
                rested.swaps += 1;
                answers.location(new);
            }
        }
        for &event in &stage.events.clone() {
            match event {
                Event::Arrived(id) => {
                    // A member that is taken to swap spots in the tick it
                    // arrives has another spot after it, so the spot before the
                    // tick is its place.
                    let place = match group.iter().position(|&m| m == id) {
                        Some(k) => spots[k].expect("a member").point,
                        None => {
                            let order = stage.orders.iter().find(|order| order.0 == id);
                            order.expect("sent").1.point
                        }
                    };
                    let apart = dist(stage.at(id), place);
                    rested.beside += usize::from(apart > i64::from(arrive_reach));
                }
                Event::Stalled(id) | Event::NeedsRoute(id) => {
                    let Some(k) = group.iter().position(|&m| m == id) else {
                        continue;
                    };
                    rested.stalled.push(id);
                    let here = stage.crowd.agent(id).unwrap().at;
                    let spot = stage.crowd.spot(id).expect("still in the group");
                    if given[k] < 5
                        && let Some(path) = stage.mesh.find_path_between(here, spot)
                    {
                        assert!(stage.crowd.set_member_route(id, path));
                        given[k] += 1;
                        answers.plain.push(given[k]);
                    }
                }
                Event::GroupArrived(_) => rested.done += 1,
                Event::Corner { .. } => {}
            }
        }
        let now: Vec<Point> = stage.crowd.agents().map(|(_, u)| u.at.point).collect();
        still = if now == was && stage.events.is_empty() {
            still + 1
        } else {
            0
        };
        was = now;
    }
    stage.record(answers);
    rested
}

/// How many of `units` have arrived.
fn arrived(stage: &Stage, units: &[AgentId]) -> usize {
    let is = |&&id: &&AgentId| stage.status(id) == Some(Status::Arrived);
    units.iter().filter(is).count()
}

/// A group of 20 units 1 m across, 50 mm apart, sent to spots 50 mm apart, 8 m
/// east and 8 m north of it: its members swap spots, wait for one another and
/// arrive beside their spots. The first 250 ticks are run twice more with no
/// retries and no arriving beside early, with `wait_ticks` as it is and at 0,
/// neither put in the answers, to see who waited.
fn group_sent_aside(origin: Point, answers: &mut Answers, counts: &mut OrderCounts) {
    let mesh = open_ground(origin, -10, -10, 20, 20);
    let goal = p(origin.x + 8_000, origin.y + 8_000);
    let set_up = |settings: CrowdSettings, answers: &mut Answers| {
        let mut stage = Stage::new(&mesh, settings);
        let units = block_of(&mut stage, typical_limits(), 20, 2, origin, 1_050, 0);
        send_as_group(&mut stage, &units, goal, 1_050, answers, |_, _| true);
        (stage, units)
    };
    let settings = CrowdSettings::for_groups(500);
    let (mut stage, units) = set_up(settings, answers);
    let reach = settings.follow.arrive_reach;
    let with = run_to_rest(&mut stage, &units, reach, answers);
    counts.beside[0] = with.beside;
    counts.arrived[0] = arrived(&stage, &units);
    counts.done += with.done;
    counts.swaps[0] = with.swaps;

    let stalled = |wait_ticks: u32| {
        let settings = CrowdSettings {
            wait_ticks,
            retries: 0,
            beside_after: 0,
            ..settings
        };
        let (mut stage, _) = set_up(settings, &mut Answers::default());
        let mut stalled = Vec::new();
        for _ in 0..250 {
            stage.step(&mut Answers::default());
            stalled.extend(stage.events.iter().filter_map(|&event| match event {
                Event::Stalled(id) => Some(id),
                _ => None,
            }));
        }
        stalled
    };
    let waiting = stalled(settings.wait_ticks);
    let without = stalled(0);
    counts.waited = without.iter().filter(|&id| !waiting.contains(id)).count();
}

/// 10 units 1 m across in no group, 2 m apart, sent one by one to one point 15
/// m east of the middle of their block.
fn units_sent_to_one_point(origin: Point, answers: &mut Answers, counts: &mut OrderCounts) {
    let mesh = open_ground(origin, -30, -10, 10, 10);
    let mut stage = Stage::new(&mesh, CrowdSettings::for_groups(500));
    let west = p(origin.x - 15_000, origin.y);
    let units = block_of(&mut stage, typical_limits(), 10, 4, west, 2_000, 0);
    for &id in &units {
        stage.send(id, origin, 2);
    }
    let reach = CrowdSettings::for_groups(500).follow.arrive_reach;
    let rested = run_to_rest(&mut stage, &[], reach, answers);
    counts.beside[1] = rested.beside;
    counts.arrived[1] = arrived(&stage, &units);
}

/// 12 units 1.5 m across on side 2 sent as a group onto 9 that stand in a
/// block, 4 radii apart, every second of them told to stand firm on the group's
/// own side and the others on side 1, with spots that keep off them
/// (`spots_round_where` with `Crowd::taken`), in a crowd of `for_groups` for
/// their radius. What `taken` answers for places all round, for three sides and
/// two radii, is asked when the group is sent, on its way and at rest.
fn group_onto_units_that_stand(origin: Point, answers: &mut Answers, counts: &mut OrderCounts) {
    let r = 750;
    let limits = Kinematics::per_second(r, 5_000, 5_000, 10_000, 6_000, 20);
    let mesh = open_ground(origin, -30, -20, 20, 20);
    let mut stage = Stage::new(&mesh, CrowdSettings::for_groups(r));
    let posts: Vec<(AgentId, Point)> = (0..9)
        .map(|k| {
            let at = p(
                origin.x + (k % 3 - 1) * 4 * r,
                origin.y + (k / 3 - 1) * 4 * r,
            );
            let firm = k % 2 == 0;
            let side = if firm { 2 } else { 1 };
            let id = stage.add(limits, 1, at, side);
            assert!(stage.crowd.set_firm(id, firm));
            (id, stage.at(id))
        })
        .collect();
    let west = p(origin.x - 20_000, origin.y);
    let units = block_of(&mut stage, limits, 12, 4, west, 3 * r, 2);

    // The places round, asked of `taken`.
    let ask = |stage: &Stage, answers: &mut Answers, counts: &mut OrderCounts| {
        for j in -5..=5 {
            for i in -10..=6 {
                let at = standing(&mesh, p(origin.x + i * 900, origin.y + j * 900));
                for side in 0..3 {
                    for radius in [r, 2_000] {
                        let taken = stage.crowd.taken(&[&mesh], 0, at, radius, side);
                        answers.plain.push(taken.into());
                        counts.taken[usize::from(!taken)] += 1;
                    }
                }
            }
        }
    };

    // The spots keep off the units that stand: what is asked, and answered, is
    // put in the answers, and every refusal counted.
    let mut asked = Vec::new();
    let side = stage.crowd.side(units[0]).unwrap();
    let mine = send_as_group(
        &mut stage,
        &units,
        origin,
        2 * r + 100,
        answers,
        |crowd, place| {
            let taken = crowd.taken(&[&mesh], 0, place, r, side);
            asked.push((place, taken));
            !taken
        },
    );
    for (place, taken) in asked {
        answers.location(place);
        answers.plain.push(taken.into());
        counts.refused += usize::from(taken);
    }
    let near = 2 * i64::from(r);
    counts.spots_on_a_unit = mine
        .iter()
        .filter(|spot| posts.iter().any(|&(_, q)| dist(spot.point, q) < near))
        .count();

    ask(&stage, answers, counts);
    for _ in 0..50 {
        stage.step(answers);
    }
    ask(&stage, answers, counts);
    let reach = CrowdSettings::for_groups(r).follow.arrive_reach;
    let rested = run_to_rest(&mut stage, &units, reach, answers);
    ask(&stage, answers, counts);
    for &(id, post) in &posts {
        counts.stood_moved = counts.stood_moved.max(dist(stage.at(id), post));
    }
    counts.beside[2] = rested.beside;
    counts.arrived[2] = arrived(&stage, &units);
    counts.done += rested.done;
    counts.swaps[1] = rested.swaps;
}

/// 20 units 1 m across, 50 mm apart, sent as a group 12 m east over open ground,
/// and 8 ticks later a wall 8 m long laid across their way, half way, with room
/// to get round either end. It cuts every member's way. With `retries` above 0
/// a member does not say so: the crowd finds it a route, no more than
/// `retry_cap` of them in a tick, so that some wait for a later one. The run to
/// a few ticks after the wall is made twice more, with `retries` 0 and with
/// `retry_cap` 0, neither put in the answers, to see who reports and who waits.
fn group_cut_off_by_a_wall(origin: Point, answers: &mut Answers, counts: &mut OrderCounts) {
    let mesh = open_ground(origin, -10, -10, 20, 10);
    let mut walled = mesh.clone();
    let wall = rect(6, -4, 7, 4).map(|q| p(origin.x + q.x, origin.y + q.y));
    walled.add_obstacle(&wall, ObstacleKind::Blocked).unwrap();
    let goal = p(origin.x + 12_000, origin.y);
    // Gives the stage a few ticks after the wall is laid, the units, the
    // members that have reported since it was, and the most that were without a
    // route after one of those ticks.
    let set_up = |settings: CrowdSettings, answers: &mut Answers| {
        let mut stage = Stage::new(&mesh, settings);
        let units = block_of(&mut stage, typical_limits(), 20, 5, origin, 1_050, 0);
        send_as_group(&mut stage, &units, goal, 1_050, answers, |_, _| true);
        for _ in 0..8 {
            stage.step(answers);
        }
        stage.mesh = &walled;
        stage.crowd.obstacles_changed();
        let (mut reported, mut queued) = (Vec::new(), 0);
        // A member looks at its route once in 4 ticks.
        for _ in 0..8 {
            stage.step(answers);
            for &event in &stage.events {
                if let Event::Stalled(id) | Event::NeedsRoute(id) = event {
                    reported.push(id);
                }
            }
            let lost = |&&id: &&AgentId| {
                matches!(stage.status(id), Some(Status::Stalled | Status::NeedsRoute))
            };
            queued = queued.max(units.iter().filter(lost).count());
        }
        (stage, units, reported, queued)
    };
    let settings = CrowdSettings::for_groups(500);
    let (mut stage, units, reported, queued) = set_up(settings, answers);
    let rested = run_to_rest(&mut stage, &units, settings.follow.arrive_reach, answers);
    counts.arrived[3] = arrived(&stage, &units);
    counts.done += rested.done;
    counts.reports = reported.len() + rested.stalled.len();
    counts.queued[0] = queued;

    let unseen = &mut Answers::default();
    let no_retries = CrowdSettings {
        retries: 0,
        ..settings
    };
    counts.lost = set_up(no_retries, unseen).2.len();
    let no_cap = CrowdSettings {
        retry_cap: 0,
        ..settings
    };
    counts.queued[1] = set_up(no_cap, unseen).3;
}

/// What a crowd of `CrowdSettings::for_groups` does, on open ground, with the
/// corner of each map at its place from `origin`: a group sent aside, units sent
/// one by one to one point, a group sent onto units that stand with spots that
/// keep off them, and a group whose way a wall cuts after it has set out. What
/// is asked and what is answered does not depend on `origin`, except by being
/// moved by it.
fn orders_answers(origin: Point) -> (Answers, OrderCounts) {
    let mut answers = Answers::default();
    let mut counts = OrderCounts::default();
    group_sent_aside(origin, &mut answers, &mut counts);
    units_sent_to_one_point(origin, &mut answers, &mut counts);
    group_onto_units_that_stand(origin, &mut answers, &mut counts);
    group_cut_off_by_a_wall(origin, &mut answers, &mut counts);
    (answers, counts)
}

/// The fingerprint of the answers above, with the maps at the origin. Like the
/// others, it must come out the same on every platform, and changes only when
/// what a crowd does with the settings of `for_groups` is meant to change.
const RECORDED_ORDERS: u64 = 0x8371_1fc3_6826_2b75;

#[test]
fn orders_with_for_groups_match_the_recorded_fingerprint() {
    let (answers, counts) = orders_answers(p(0, 0));
    // FNV-1a over every number of every answer.
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    let mut mix = |value: i64| {
        for byte in value.to_le_bytes() {
            hash = (hash ^ u64::from(byte)).wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    answers.plain.iter().for_each(|&n| mix(n));
    answers.points.iter().for_each(|q| {
        mix(q.x.into());
        mix(q.y.into());
    });
    // The answers must be worth fingerprinting. Where a figure is the point it
    // is exact; elsewhere the bound leaves room round what was measured, which
    // is in the comment.
    assert!(answers.plain.len() > 10_000, "{}", answers.plain.len());
    // Units arrive beside: 4 of the group of 20, 5 of the 10 sent one by one,
    // which is half of them, and 5 of the 12 sent onto units that stand.
    assert!(
        counts.beside[0] > 0 && counts.beside[1] > 3 && counts.beside[2] > 0,
        "{counts:?}"
    );
    // All arrive, and all three groups are done.
    assert!(
        counts.arrived == [20, 10, 12, 20] && counts.done == 3,
        "{counts:?}"
    );
    // Members swap spots (6 changes of a spot in the group sent aside and 10
    // in the other), and 3 of the group sent aside report `Stalled` with no
    // wait, and do not with it, where the crowd tries nothing for them.
    assert!(counts.swaps.iter().all(|&n| n > 0), "{counts:?}");
    assert!(counts.waited > 0, "{counts:?}");
    // Spots keep off the units that stand (21 places refused), and no unit that
    // stands is moved by a millimetre.
    assert!(
        counts.spots_on_a_unit == 0 && counts.refused > 10 && counts.stood_moved == 0,
        "{counts:?}"
    );
    // `taken` says yes 1904 times and no 1462 times.
    assert!(
        counts.taken[0] > 1_000 && counts.taken[1] > 1_000,
        "{counts:?}"
    );
    // Where a wall cuts a group's way, the crowd finds the routes itself and
    // says nothing, where with no retries all 20 members report `NeedsRoute`.
    assert!(counts.lost > 10 && counts.reports == 0, "{counts:?}");
    // Up to 4 of them wait for a later tick, and none does with no cap.
    assert!(counts.queued[0] > 0 && counts.queued[1] == 0, "{counts:?}");
    assert_eq!(
        hash, RECORDED_ORDERS,
        "orders with for_groups changed; if that is intended, set RECORDED_ORDERS to {hash:#018x}"
    );
}

#[test]
fn moving_the_map_moves_every_order_by_as_much() {
    let offset = p(-123_457, 98_761);
    let ((here, here_counts), (there, there_counts)) =
        (orders_answers(p(0, 0)), orders_answers(offset));
    assert_eq!(here.plain, there.plain);
    assert_eq!(here_counts, there_counts);
    let moved = |q: &Point| p(q.x + offset.x, q.y + offset.y);
    assert_eq!(
        here.points.iter().map(moved).collect::<Vec<_>>(),
        there.points
    );
}

#[test]
fn the_same_orders_built_twice_answer_the_same() {
    assert_eq!(orders_answers(p(0, 0)), orders_answers(p(0, 0)));
}
