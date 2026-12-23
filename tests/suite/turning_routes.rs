//! Units that drive through their turns, following routes: how fast they go,
//! where they end up and what they touch, beside units that slow for their
//! turns on the same ground. The kinds are [`turning_kinds`] and the pivots
//! [`pivots`].
//!
//! Where a test compares the two, both are run in that test, on the same
//! ground and from the same start.

use super::support::*;
use super::town_map::Town;

/// The ticks that a lone follower is given to get 500 mm nearer its goal
/// before it is stalled, without the time of a half turn.
const STALL_TICKS: u32 = 40;

/// The most ticks that a unit is given on open ground and in the corridors.
const MOST_TICKS: u32 = 1200;

/// The places of the four ways of turning in [`rules`].
const SLOWING: usize = 0;
const DRIVE15: usize = 1;
const DRIVE90: usize = 2;
const DRIVE180: usize = 3;

/// How many threads a test with many units runs them on.
const THREADS: usize = 4;

/// The four ways of turning that the tests compare: slowing for a turn, which
/// is the default, and driving through it with each of the [`pivots`].
fn rules(limits: Kinematics) -> [(&'static str, Kinematics); 4] {
    let [narrow, quarter, half] = pivots().map(|(name, pivot)| (name, limits.driving(pivot)));
    [("slowing", limits), narrow, quarter, half]
}

/// The settings of a follower on its own: the distances that
/// [`CrowdSettings::for_radius`] gives a unit of this radius, and
/// [`STALL_TICKS`].
fn settings_of(limits: &Kinematics) -> FollowSettings {
    FollowSettings {
        stall_ticks: STALL_TICKS,
        ..CrowdSettings::for_radius(limits.radius).follow
    }
}

/// A unit at `start` that faces `heading` and follows `follow`, with the
/// settings of [`settings_of`] and the time of a half turn added.
fn unit_at<'a>(
    mesh: &'a NavMesh,
    start: Point,
    heading: Angle,
    follow: Follow,
    limits: Kinematics,
) -> Drive<'a> {
    let mut drive = Drive::new(mesh, standing(mesh, start), heading, follow, limits);
    drive.settings = settings_of(&limits).with_turn_time(&limits);
    drive
}

/// What a unit did on its way.
#[derive(Clone, Copy, Debug)]
struct Journey {
    /// What the route said at the end of the way, `Moving` if the time ran out.
    end: Status,
    /// The ticks from the start to the end of the way, or to the end of the
    /// time.
    ticks: u32,
    /// The ticks on the way, not counting the last, on which the unit stood.
    standing: u32,
    /// The ticks on which a wall held the unit: it had speed and went less
    /// than 99 per cent of it.
    held: u32,
    /// The most ticks running that a wall held it.
    longest_held: u32,
}

/// Runs a unit until its route ends or `most` ticks have passed, and then,
/// if the route has ended, until it has stopped. The trace of the drive holds
/// every tick, the ticks on the way being the first `Journey::ticks`.
fn travel(drive: &mut Drive<'_>, most: u32) -> Journey {
    let mut journey = Journey {
        end: Status::Moving,
        ticks: 0,
        standing: 0,
        held: 0,
        longest_held: 0,
    };
    let mut running = 0;
    for _ in 0..most {
        drive.tick();
        journey.ticks += 1;
        let speed = drive.mover.speed;
        let moved = drive.mover.velocity.speed();
        if speed > 0 && u64::from(moved) * 100 < u64::from(speed) * 99 {
            journey.held += 1;
            running += 1;
            journey.longest_held = journey.longest_held.max(running);
        } else {
            running = 0;
        }
        if drive.follow.status() != Status::Moving {
            break;
        }
        journey.standing += u32::from(speed == 0);
    }
    journey.end = drive.follow.status();
    for _ in 0..300 {
        if journey.end == Status::Moving || drive.mover.speed == 0 {
            break;
        }
        drive.tick();
    }
    journey
}

/// The answer of `run` for every number below `count`, in the order of the
/// numbers, worked out on a few threads.
fn in_parallel<T: Send>(count: usize, run: impl Fn(usize) -> T + Sync) -> Vec<T> {
    std::thread::scope(|scope| {
        let run = &run;
        let threads: Vec<_> = (0..THREADS)
            .map(|first| {
                scope.spawn(move || {
                    let mine = (first..count).step_by(THREADS);
                    mine.map(run).collect::<Vec<T>>()
                })
            })
            .collect();
        let mut answers: Vec<_> = threads
            .into_iter()
            .map(|thread| {
                thread
                    .join()
                    .unwrap_or_else(|panic| std::panic::resume_unwind(panic))
                    .into_iter()
            })
            .collect();
        (0..count)
            .map(|number| answers[number % THREADS].next().expect("an answer"))
            .collect()
    })
}

// ------------------------------------------------------------ open ground

/// The radius, in micrometres, of the circle a unit turns in at top speed.
fn turning_radius(limits: &Kinematics) -> u64 {
    // 2^32 / (2 pi), rounded: angle units in a radian.
    const RADIAN: u64 = 683_565_276;
    u64::from(limits.top_speed) * RADIAN / u64::from(limits.turn.0)
}

/// Ticks that a unit needs at top speed for `mm` millimetres, rounded up.
fn ideal_ticks(mm: i64, top_speed: u32) -> i64 {
    (mm * 1000 + i64::from(top_speed) - 1) / i64::from(top_speed)
}

/// A square of open ground 200 m a side as one polygon.
fn square() -> NavMesh {
    let side = 200 * M;
    let corners = [p(0, 0), p(side, 0), p(side, side), p(0, side)];
    NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]]).unwrap()
}

/// The middle of the [`square`].
const MIDDLE: Point = Point::new(100 * M, 100 * M);

/// What came of a unit sent back the way it came.
struct UTurn {
    journey: Journey,
    /// The furthest the unit went to the side of the line it was on, in
    /// millimetres.
    swing: i64,
    /// The furthest it went on past the place where it was turned round, in
    /// millimetres.
    past: i64,
}

/// How far the unit of a drive went to the side of the line `y = MIDDLE.y`,
/// and how far past `x`.
fn reach_of(drive: &Drive<'_>, x: i32) -> (i64, i64) {
    let points = drive.trace.iter().map(|sample| sample.at.point);
    let side = points
        .clone()
        .map(|q| i64::from(q.y - MIDDLE.y).abs())
        .max();
    let past = points.map(|q| i64::from(q.x - x)).max();
    (side.unwrap_or(0), past.unwrap_or(0).max(0))
}

/// A unit at rest in the middle of the [`square`], facing east, sent 30 m
/// west.
fn u_turn_from_rest(mesh: &NavMesh, limits: Kinematics) -> UTurn {
    let goal = p(MIDDLE.x - 30 * M, MIDDLE.y);
    let follow = Follow::through(vec![MIDDLE, goal]);
    let mut drive = unit_at(mesh, MIDDLE, Angle::ZERO, follow, limits);
    let journey = travel(&mut drive, MOST_TICKS);
    let (swing, past) = reach_of(&drive, MIDDLE.x);
    UTurn {
        journey,
        swing,
        past,
    }
}

/// A unit driving east from 40 m west of the middle of the [`square`], whose
/// route is replaced, once it is at the middle, by one to 30 m west of it.
/// Its stall time is that of [`unit_at`], or `stall_ticks`, if given, once it
/// has been turned round.
fn u_turn_at_speed(mesh: &NavMesh, limits: Kinematics, stall_ticks: Option<u32>) -> UTurn {
    let (start, far) = (
        p(MIDDLE.x - 40 * M, MIDDLE.y),
        p(MIDDLE.x + 40 * M, MIDDLE.y),
    );
    let goal = p(MIDDLE.x - 30 * M, MIDDLE.y);
    let follow = Follow::through(vec![start, far]);
    let mut drive = unit_at(mesh, start, Angle::ZERO, follow, limits);
    for _ in 0..MOST_TICKS {
        drive.tick();
        if drive.mover.at.point.x >= MIDDLE.x {
            break;
        }
    }
    let here = drive.mover.at.point;
    assert!(here.x >= MIDDLE.x, "never reached the middle: {here:?}");
    drive.follow = Follow::through(vec![here, goal]);
    if let Some(stall_ticks) = stall_ticks {
        drive.settings.stall_ticks = stall_ticks;
    }
    (drive.tick, drive.trace) = (0, Vec::new());
    let journey = travel(&mut drive, MOST_TICKS);
    let (swing, past) = reach_of(&drive, here.x);
    UTurn {
        journey,
        swing,
        past,
    }
}

// -------------------------------------------------------------- the sweep

/// The starts of the arrival sweep, as distances west of the goal: a quarter
/// of the radius of the unit, a half, once, two and a half, five and fifteen
/// times it.
fn sweep_distances(radius: Coord) -> [Coord; 6] {
    [1, 2, 4, 10, 20, 60].map(|quarters| radius * quarters / 4)
}

/// The 16 headings of the sweep, a sixteenth of a turn apart.
const HEADINGS: u32 = 16;

/// A unit at rest `distance` west of the middle of the [`square`], facing the
/// `k`th sixteenth of a turn, sent to the middle, with `stall_ticks` to stall
/// in.
fn sweep_run(
    mesh: &NavMesh,
    limits: Kinematics,
    stall_ticks: u32,
    distance: Coord,
    k: u32,
) -> Journey {
    let start = p(MIDDLE.x - distance, MIDDLE.y);
    let follow = Follow::through(vec![start, MIDDLE]);
    let mut drive = unit_at(mesh, start, Angle(k << 28), follow, limits);
    drive.settings.stall_ticks = stall_ticks;
    travel(&mut drive, MOST_TICKS)
}

#[test]
fn every_unit_arrives_from_every_start_round_its_goal() {
    let mesh = square();
    for (kind, limits) in turning_kinds() {
        let settings = settings_of(&limits);
        let turned = settings.with_turn_time(&limits).stall_ticks;
        for stall_ticks in [turned, settings.stall_ticks] {
            let distances = sweep_distances(limits.radius);
            // The most ticks over the time at top speed, for each rule.
            let worst = rules(limits).map(|(rule, limits)| {
                let runs = distances.len() * HEADINGS as usize;
                let lates = in_parallel(runs, |run| {
                    let distance = distances[run / HEADINGS as usize];
                    let k = run as u32 % HEADINGS;
                    let journey = sweep_run(&mesh, limits, stall_ticks, distance, k);
                    let ideal = ideal_ticks(i64::from(distance), limits.top_speed);
                    (journey.end == Status::Arrived).then(|| i64::from(journey.ticks) - ideal)
                });
                let arrived = lates.iter().flatten().count();
                assert_eq!(arrived, 96, "{kind}, {rule}, stall {stall_ticks}");
                lates.into_iter().flatten().max().expect("96 runs")
            });
            for ((rule, _), worst_of) in rules(limits).iter().zip(worst) {
                assert!(
                    100 * worst_of <= 135 * worst[SLOWING] + 200,
                    "{kind}, {rule}, stall {stall_ticks}: {worst_of} ticks late, {} for slowing",
                    worst[SLOWING]
                );
            }
        }
    }
}

// --------------------------------------------------------------- U-turns

#[test]
fn a_driving_unit_that_never_stands_turns_about_from_rest_no_later_than_one_that_slows() {
    let mesh = square();
    for (kind, limits) in turning_kinds() {
        let rules = rules(limits);
        let [today, drive] = [SLOWING, DRIVE180].map(|rule| u_turn_from_rest(&mesh, rules[rule].1));
        assert_eq!(today.journey.end, Status::Arrived, "{kind}");
        assert_eq!(drive.journey.end, Status::Arrived, "{kind}");
        assert_eq!(drive.journey.standing, 0, "{kind}");
        assert!(
            drive.journey.ticks <= today.journey.ticks,
            "{kind}: {} ticks, {} for slowing",
            drive.journey.ticks,
            today.journey.ticks
        );
        // No further to the side than one turning radius.
        let radius = turning_radius(&limits);
        assert!(
            drive.swing as u64 * 1000 <= radius,
            "{kind}: {} mm to the side, the turning radius is {radius} um",
            drive.swing
        );
    }
}

#[test]
fn a_driving_unit_turns_about_at_speed_no_later_than_one_that_slows() {
    let mesh = square();
    for (kind, limits) in turning_kinds() {
        let rules = rules(limits);
        let [today, drive] =
            [SLOWING, DRIVE180].map(|rule| u_turn_at_speed(&mesh, rules[rule].1, None));
        assert_eq!(today.journey.end, Status::Arrived, "{kind}");
        assert_eq!(drive.journey.end, Status::Arrived, "{kind}");
        assert_eq!(drive.journey.standing, 0, "{kind}");
        assert!(
            drive.journey.ticks <= today.journey.ticks,
            "{kind}: {} ticks, {} for slowing",
            drive.journey.ticks,
            today.journey.ticks
        );
        // No further to the side than 2.1 turning radii.
        let radius = turning_radius(&limits);
        assert!(
            drive.swing as u64 * 10_000 <= 21 * radius,
            "{kind}: {} mm to the side, the turning radius is {radius} um",
            drive.swing
        );
        // No more than a quarter as far again past where it was turned round.
        assert!(
            4 * drive.past <= 5 * today.past,
            "{kind}: {} mm past, {} for slowing",
            drive.past,
            today.past
        );
    }
}

#[test]
fn a_slow_turner_is_stalled_in_a_u_turn_unless_its_stall_time_has_a_half_turn() {
    let mesh = square();
    let [.., (kind, limits)] = turning_kinds();
    assert_eq!(kind, "town-large");
    let short = u_turn_at_speed(&mesh, limits, Some(STALL_TICKS));
    assert_eq!(short.journey.end, Status::Stalled);
    let long = u_turn_at_speed(&mesh, limits, None);
    assert_eq!(long.journey.end, Status::Arrived);
}

#[test]
fn the_time_of_a_half_turn_is_added_to_the_stall_time() {
    // A half turn is 11, 10 and 35 ticks.
    for ((kind, limits), ticks) in turning_kinds().into_iter().zip([11, 10, 35]) {
        let settings = settings_of(&limits);
        let expected = FollowSettings {
            stall_ticks: STALL_TICKS + ticks,
            ..settings
        };
        assert_eq!(settings.with_turn_time(&limits), expected, "{kind}");
        // A unit that cannot turn gets nothing added.
        let stuck = Kinematics {
            turn: Angle::ZERO,
            ..limits
        };
        assert_eq!(settings.with_turn_time(&stuck), settings, "{kind}");
    }
}

// ------------------------------------------------------------- corridors

/// A mesh from a grid of rectangles: `xs` and `ys` are the lines, and each
/// cell `(i, j)` of `cells` is the rectangle from `xs[i]` to `xs[i + 1]` and
/// from `ys[j]` to `ys[j + 1]`. Every rectangle has its own four corners, so
/// neighbours share whole edges.
fn grid(xs: &[i32], ys: &[i32], cells: &[(usize, usize)]) -> NavMesh {
    let vertex = |i: usize, j: usize| (j * xs.len() + i) as u32;
    let vertices: Vec<Point> = ys
        .iter()
        .flat_map(|&y| xs.iter().map(move |&x| p(x, y)))
        .collect();
    let polygons: Vec<[u32; 4]> = cells
        .iter()
        .map(|&(i, j)| {
            [
                vertex(i, j),
                vertex(i + 1, j),
                vertex(i + 1, j + 1),
                vertex(i, j + 1),
            ]
        })
        .collect();
    NavMesh::from_polygons(&vertices, &polygons).unwrap()
}

/// A way round corners, with walls that have a thickness.
struct Corridor {
    name: String,
    /// A hairpin, round the end of a wall; otherwise an L.
    hairpin: bool,
    /// The width of the corridor, in metres.
    width: i32,
    mesh: NavMesh,
    start: Point,
    goal: Point,
}

/// L corridors 2, 4, 8 and 16 m wide, each leg 60 m long, and hairpins 4 and
/// 8 m wide round a wall 1 and 4 m thick.
fn corridors() -> Vec<Corridor> {
    let mut corridors = Vec::new();
    for width in [2, 4, 8, 16] {
        let w = width * M;
        // The west part, the corner square and the north arm.
        let mesh = grid(
            &[0, 60 * M - w, 60 * M],
            &[0, w, 60 * M],
            &[(0, 0), (1, 0), (1, 1)],
        );
        corridors.push(Corridor {
            name: format!("L corridor {width} m wide"),
            hairpin: false,
            width,
            mesh,
            start: p(5 * M, w / 2),
            goal: p(60 * M - w / 2, 55 * M),
        });
    }
    for width in [4, 8] {
        for thick in [1, 4] {
            let (w, t) = (width * M, thick * M);
            // Two corridors 60 m long, one above the other, joined at the
            // east end.
            let mesh = grid(
                &[0, 60 * M, 60 * M + w],
                &[0, w, w + t, 2 * w + t],
                &[(0, 0), (0, 2), (1, 0), (1, 1), (1, 2)],
            );
            corridors.push(Corridor {
                name: format!("hairpin {width} m wide round a wall {thick} m thick"),
                hairpin: true,
                width,
                mesh,
                start: p(5 * M, w / 2),
                goal: p(5 * M, w + t + w / 2),
            });
        }
    }
    corridors
}

/// What came of a unit that went round the corners of a corridor.
struct Round {
    journey: Journey,
    /// The least speed on a tick within 5 m of a corner of the route, in
    /// micrometres a tick.
    least: u32,
}

/// A unit that starts facing east at the start of a corridor and follows the
/// route through it.
fn go_round(corridor: &Corridor, limits: Kinematics) -> Round {
    let Corridor {
        mesh, start, goal, ..
    } = corridor;
    let path = mesh.find_path(*start, *goal, 0).unwrap();
    check_path(mesh, &path, *start, *goal);
    let corners = path.points[1..path.points.len() - 1].to_vec();
    let mut drive = unit_at(mesh, *start, Angle::ZERO, Follow::new(path), limits);
    let journey = travel(&mut drive, MOST_TICKS);
    let least = drive.trace[..journey.ticks as usize]
        .iter()
        .filter(|sample| corners.iter().any(|&c| dist(sample.at.point, c) <= 5000))
        .map(|sample| sample.speed)
        .min()
        .expect("a tick near a corner");
    Round { journey, least }
}

#[test]
fn a_driving_unit_goes_round_l_corners_and_hairpins_no_later_than_one_that_slows() {
    let corridors = corridors();
    for (kind, limits) in turning_kinds() {
        let rules = rules(limits);
        for corridor in &corridors {
            let today = go_round(corridor, rules[SLOWING].1);
            assert_eq!(
                today.journey.end,
                Status::Arrived,
                "{kind}, {}",
                corridor.name
            );
            for place in [DRIVE90, DRIVE180] {
                let (rule, limits) = rules[place];
                let drive = go_round(corridor, limits);
                let why = format!("{kind}, {rule}, {}", corridor.name);
                assert_eq!(drive.journey.end, Status::Arrived, "{why}");
                assert!(
                    drive.journey.ticks <= today.journey.ticks,
                    "{why}: {} ticks, {} for slowing",
                    drive.journey.ticks,
                    today.journey.ticks
                );
                // At least half as fast again round an L, and at least three
                // times as fast round a hairpin for a unit that never stands.
                let faster = if !corridor.hairpin {
                    2 * u64::from(drive.least) >= 3 * u64::from(today.least)
                } else {
                    place != DRIVE180 || u64::from(drive.least) >= 3 * u64::from(today.least)
                };
                assert!(
                    faster,
                    "{why}: {} um a tick at least, {} for slowing",
                    drive.least, today.least
                );
                // A wall holds no unit in a wide L, few in a narrow one and
                // next to none in a hairpin.
                let most = match (corridor.hairpin, corridor.width) {
                    (true, _) => 1,
                    (false, 2) => 8,
                    (false, _) => 0,
                };
                assert!(
                    drive.journey.held <= most,
                    "{why}: held by a wall for {} ticks",
                    drive.journey.held
                );
            }
        }
    }
}

#[test]
fn a_unit_that_stands_for_sharp_turns_arrives_no_more_than_15_per_cent_later() {
    let mesh = square();
    let corridors = corridors();
    for (kind, limits) in turning_kinds() {
        let rules = rules(limits);
        let journeys = [SLOWING, DRIVE15].map(|rule| {
            let limits = rules[rule].1;
            let mut journeys = vec![
                (
                    "a U-turn from rest".to_string(),
                    u_turn_from_rest(&mesh, limits).journey,
                ),
                (
                    "a U-turn at speed".to_string(),
                    u_turn_at_speed(&mesh, limits, None).journey,
                ),
            ];
            for corridor in &corridors {
                journeys.push((corridor.name.clone(), go_round(corridor, limits).journey));
            }
            journeys
        });
        let [today, drive] = journeys;
        for ((scene, today), (_, drive)) in today.iter().zip(&drive) {
            assert_eq!(today.end, Status::Arrived, "{kind}, {scene}");
            assert_eq!(drive.end, Status::Arrived, "{kind}, {scene}");
            assert!(
                100 * drive.ticks <= 115 * today.ticks,
                "{kind}, {scene}: {} ticks, {} for slowing",
                drive.ticks,
                today.ticks
            );
        }

        // From the 96 starts round a goal, the last unit to arrive: at tick
        // 51, 99 and 170 for the three kinds, against 47, 95 and 157. The trips
        // are short, so all 96 together take 13.7, 6.7 and 15.5 per cent more
        // ticks: a unit that stands to turn stands for much of each.
        let stall_ticks = settings_of(&limits).with_turn_time(&limits).stall_ticks;
        let distances = sweep_distances(limits.radius);
        let [today, drive] = [SLOWING, DRIVE15].map(|rule| {
            let limits = rules[rule].1;
            let journeys = in_parallel(distances.len() * HEADINGS as usize, |run| {
                let distance = distances[run / HEADINGS as usize];
                sweep_run(&mesh, limits, stall_ticks, distance, run as u32 % HEADINGS)
            });
            let arrived = journeys
                .iter()
                .all(|journey| journey.end == Status::Arrived);
            assert!(arrived, "{kind}, the 96 starts");
            journeys.iter().map(|journey| journey.ticks).max().unwrap()
        });
        assert!(
            100 * drive <= 115 * today,
            "{kind}, the 96 starts: the last arrives at tick {drive}, {today} for slowing"
        );
    }
}

// ------------------------------------------------------- the corner pace

#[test]
fn a_driving_unit_slows_for_a_sharp_corner_and_not_for_a_straight_one() {
    // The unit of the slowing test in `following`: 500 mm in radius, 250 000
    // um a tick at most, braking by 25 000 um a tick, turning 6000 mrad/s,
    // which is 300 mrad a tick.
    let limits = typical_limits();
    let mesh = field();
    let (start, corner, goal) = (p(2 * M, 10 * M), p(10 * M, 10 * M), p(18 * M, 10 * M));
    // An arc of radius r through a right angle swings r (1 - cos 90 degrees),
    // which is r, away from the corner. So the arc that stays within the unit's
    // radius of the corner has a radius of 500 mm, and a unit that turns 300
    // mrad a tick drives it at 500 mm times 0.3, 150 000 um a tick.
    let pace = i128::from(limits.radius) * 300;
    assert_eq!(pace, 150_000);

    for pivot in [Angle::HALF, Angle::QUARTER] {
        // The speed at the tick that passes the corner, and how far from the
        // corner, in micrometres, that tick began.
        let passing = |points: Vec<Point>| {
            let follow = Follow::through(points).with_stagger(1);
            let mut run = Drive::new(
                &mesh,
                standing(&mesh, start),
                Angle::ZERO,
                follow,
                limits.driving(pivot),
            );
            run.settings.sight_every = u32::MAX;
            run.run(400);
            assert_eq!(run.follow.status(), Status::Arrived);
            let at = run.trace.iter().position(|s| s.next == 2).unwrap();
            let (x, y) = run.trace[at - 1].exact;
            let (dx, dy) = (
                i128::from(corner.x) * 1000 - i128::from(x),
                i128::from(corner.y) * 1000 - i128::from(y),
            );
            let left = (dx * dx + dy * dy).unsigned_abs().isqrt() as i128;
            (i128::from(run.trace[at].speed), left)
        };

        // Straight on, at top speed.
        let (straight, _) = passing(vec![start, corner, goal]);
        assert_eq!(straight, 250_000);

        // Round the right angle the unit brakes for the pace of the corner, so
        // at the tick that passes it, which begins `left` from the corner, it
        // goes at the most speed v from which braking by b a tick slows to the
        // pace in that distance: v (v + b) <= 2 b left + pace (pace + b).
        let (speed, left) = passing(vec![start, corner, p(10 * M, 18 * M)]);
        let brake = i128::from(limits.brake);
        let room = 2 * brake * left + pace * (pace + brake);
        assert!(
            speed * (speed + brake) <= room && (speed + 1) * (speed + 1 + brake) > room,
            "{speed} um a tick, {left} um from the corner"
        );
        // Slower than straight on, and faster than a unit that slows for its
        // turns, which means to stop on the corner and passes it at no more
        // than 165 000 um a tick.
        assert_eq!(speed, 227_617, "{left} um from the corner");
    }
}

// ----------------------------------------------------- many routes at once

/// One route to be followed.
struct Trip<'a> {
    mesh: &'a NavMesh,
    path: Path,
    heading: Angle,
    stagger: u32,
    /// The most ticks the unit is given.
    most: u32,
}

/// What the units of one rule did on a set of routes.
#[derive(Debug, Default)]
struct Totals {
    arrived: usize,
    /// Units that arrived and stopped within 120 mm of the goal.
    stopped_near: usize,
    needed_a_route: usize,
    /// The ticks on the way, summed over the units.
    ticks: u64,
    standing: u64,
    held: u64,
    longest_held: u32,
}

/// Follows every trip with units of each of the [`rules`] of `limits`, and
/// gives the totals of each rule, in their order.
fn follow_all(trips: &[Trip], limits: Kinematics) -> [Totals; 4] {
    let rules = rules(limits);
    let runs = in_parallel(trips.len() * rules.len(), |run| {
        let (trip, limits) = (&trips[run / rules.len()], rules[run % rules.len()].1);
        let (start, goal) = (trip.path.points[0], *trip.path.points.last().unwrap());
        let follow = Follow::new(trip.path.clone()).with_stagger(trip.stagger);
        let mut drive = unit_at(trip.mesh, start, trip.heading, follow, limits);
        let journey = travel(&mut drive, trip.most);
        let stopped_near = journey.end == Status::Arrived
            && drive.mover.speed == 0
            && dist(drive.mover.at.point, goal) <= 120;
        (journey, stopped_near)
    });
    let mut totals: [Totals; 4] = Default::default();
    for (run, (journey, stopped_near)) in runs.into_iter().enumerate() {
        let totals = &mut totals[run % rules.len()];
        totals.arrived += usize::from(journey.end == Status::Arrived);
        totals.stopped_near += usize::from(stopped_near);
        totals.needed_a_route += usize::from(journey.end == Status::NeedsRoute);
        totals.ticks += u64::from(journey.ticks);
        totals.standing += u64::from(journey.standing);
        totals.held += u64::from(journey.held);
        totals.longest_held = totals.longest_held.max(journey.longest_held);
    }
    totals
}

#[test]
fn driving_units_follow_routes_across_random_maps_and_stop_on_their_goals() {
    let limits = typical_limits();
    // The 360 routes of `units_follow_routes_across_random_maps_and_arrive`.
    let maps: Vec<(u64, Rng, Map)> = (1..=12_u64)
        .map(|seed| {
            let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
            let map = Map::random(&mut rng, 20, 14, 20 + 2 * seed as usize);
            (seed, rng, map)
        })
        .collect();
    let meshes: Vec<NavMesh> = maps.iter().map(|(_, _, map)| map.navmesh()).collect();
    let mut trips = Vec::new();
    for ((_, mut rng, map), mesh) in maps.into_iter().zip(&meshes) {
        let regions = map.regions();
        let free: Vec<usize> = (0..map.blocked.len())
            .filter(|&cell| !map.blocked[cell])
            .collect();
        for unit in 0..30_u32 {
            let (from, to) = loop {
                let (from, to) = (free[rng.below(free.len())], free[rng.below(free.len())]);
                if from != to && regions[from] == regions[to] {
                    break (from, to);
                }
            };
            let path = mesh.find_path(map.centre(from), map.centre(to), 0).unwrap();
            let most = (path.length() / 250 + 200) as u32;
            let heading = Angle(rng.below(1 << 32) as u32);
            trips.push(Trip {
                mesh,
                path,
                heading,
                stagger: unit,
                most,
            });
        }
    }

    let totals = follow_all(&trips, limits);
    let today = &totals[SLOWING];
    for ((rule, _), totals) in rules(limits).iter().zip(&totals) {
        assert_eq!(totals.arrived, 360, "{rule}: {totals:?}");
        assert_eq!(totals.stopped_near, 360, "{rule}: {totals:?}");
        assert!(
            100 * totals.held <= 115 * today.held,
            "{rule}: held by a wall {} ticks, {} for slowing",
            totals.held,
            today.held
        );
    }
    assert_eq!(totals[DRIVE180].standing, 0, "{:?}", totals[DRIVE180]);
    // A unit that stands for sharp turns is no more than 15 per cent slower.
    assert!(
        100 * totals[DRIVE15].ticks <= 115 * today.ticks,
        "{} ticks, {} for slowing",
        totals[DRIVE15].ticks,
        today.ticks
    );
}

// ------------------------------------------------------------------ town

/// 300 routes across a mesh of the town: between places on it drawn from a
/// fixed seed, at least 20 m long, with the heading of the unit that takes
/// each.
fn town_routes(mesh: &NavMesh) -> Vec<(Path, Angle)> {
    let mut rng = Rng(0x5EED_0009_u64.wrapping_mul(0x9E37_79B9_7F4A_7C15));
    let mut routes = Vec::new();
    for _ in 0..200_000 {
        if routes.len() == 300 {
            break;
        }
        let a = p(rng.below(600_000) as i32, rng.below(720_000) as i32);
        let b = p(rng.below(600_000) as i32, rng.below(720_000) as i32);
        let heading = Angle(rng.below(1 << 32) as u32);
        let (Some(from), Some(to)) = (mesh.nearest(a, 0), mesh.nearest(b, 0)) else {
            continue;
        };
        let Some(path) = mesh.find_path_between(from, to) else {
            continue;
        };
        if path.length() >= 20_000 {
            routes.push((path, heading));
        }
    }
    assert_eq!(routes.len(), 300);
    routes
}

/// Units of one of the [`turning_kinds`] across the town of seed 1, on its
/// mesh for units of 3.5 m if `large` and of 2 m if not, held to `walls` per
/// cent of the ticks that units that slow are held by a wall.
fn cross_the_town(kind: &str, large: bool, walls: u64) {
    let limits = turning_kinds()
        .into_iter()
        .find(|&(name, _)| name == kind)
        .expect("a kind")
        .1;
    let town = Town::new(1);
    let mesh = if large { &town.large } else { &town.small };
    let trips: Vec<Trip> = town_routes(mesh)
        .into_iter()
        .map(|(path, heading)| {
            let ideal = ideal_ticks(path.length(), limits.top_speed);
            Trip {
                mesh,
                path,
                heading,
                stagger: 0,
                most: (ideal * 3 + 400) as u32,
            }
        })
        .collect();

    let totals = follow_all(&trips, limits);
    let today = &totals[SLOWING];
    for (place, ((rule, _), totals)) in rules(limits).iter().zip(&totals).enumerate() {
        let why = format!("{kind}, {rule}: {totals:?}, slowing {today:?}");
        assert_eq!(totals.arrived, 300, "{why}");
        assert_eq!(totals.needed_a_route, 0, "{why}");
        if place == SLOWING {
            continue;
        }
        // The ticks of all the units together: no more than 0.2 per cent over,
        // or 4 per cent for a unit that stands for sharp turns.
        let most = if place == DRIVE15 { 1040 } else { 1002 };
        assert!(1000 * totals.ticks <= most * today.ticks, "{why}");
        assert!(100 * totals.held <= walls * today.held, "{why}");
        assert!(totals.longest_held <= 30, "{why}");
    }
    assert_eq!(
        totals[DRIVE180].standing, 0,
        "{kind}: {:?}",
        totals[DRIVE180]
    );
}

#[test]
fn small_units_that_drive_cross_the_town_about_as_soon_as_ones_that_slow() {
    cross_the_town("small", false, 115);
}

#[test]
fn small_town_units_that_drive_cross_the_town_about_as_soon_as_ones_that_slow() {
    cross_the_town("town-small", false, 115);
}

#[test]
fn large_town_units_that_drive_cross_the_town_about_as_soon_as_ones_that_slow() {
    cross_the_town("town-large", true, 210);
}
