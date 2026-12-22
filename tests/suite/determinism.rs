//! Routes must come out as the same bits everywhere. Lockstep peers on
//! different machines exchange only their inputs, so any difference in a
//! route is a desync.

use super::support::*;
use super::town_map::{Order, Town};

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
