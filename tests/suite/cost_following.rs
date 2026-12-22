//! Followers, groups and crowds on ground that carries a cost. Cost changes
//! which way a route goes and nothing else, so a unit that follows a route must
//! not undo the route's choice by cutting a corner over a cost area it went
//! round: it skips ahead, and passes a corner by being near it, only by a
//! sight that never steps onto ground that costs more than the ground it steps
//! from. From ordinary ground that is a sight over ordinary ground; from
//! inside a cost area it is the whole of the area and what is cheaper beyond.
//! These tests drive units along routes over cost areas and look at where they
//! went and whether they arrived; the way the routes themselves pay the cost
//! is tested in `costs`.

use super::costs::dear_cells;
use super::support::*;

/// A 100 m square of ground in one polygon.
fn square() -> NavMesh {
    let side = 100 * M;
    let corners = [p(0, 0), p(side, 0), p(side, side), p(0, side)];
    NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]]).unwrap()
}

/// The square with `areas` laid over it.
fn square_with(areas: &[(Vec<Point>, ObstacleKind)]) -> NavMesh {
    let mut mesh = square();
    for (shape, kind) in areas {
        mesh.add_obstacle(shape, *kind).unwrap();
    }
    mesh
}

/// Thirty metres to each side of the middle of the square, on its middle line.
const START: Point = Point::new(20 * M, 50 * M);
const GOAL: Point = Point::new(80 * M, 50 * M);

/// How far inside a rectangle made by [`rect`] a point is, in millimetres: 0
/// on its border and outside it.
fn inside_by(shape: &[Point], q: Point) -> i32 {
    let (low, high) = (shape[0], shape[2]);
    let depth = (q.x - low.x)
        .min(high.x - q.x)
        .min(q.y - low.y)
        .min(high.y - q.y);
    depth.max(0)
}

/// How far into `area` a unit that follows `path` over `mesh` went, and how it
/// ended: its status, how far it is from `goal`, and the most it went inside.
fn driven(mesh: &NavMesh, path: Path, heading: Angle, area: &[Point]) -> (Status, i64, i32) {
    let goal = *path.points.last().unwrap();
    let mut run = Drive::along(mesh, path, heading, typical_limits());
    run.run(3000);
    let deepest = run
        .trace
        .iter()
        .map(|sample| inside_by(area, sample.at.point))
        .max()
        .unwrap();
    (run.follow.status(), dist(run.mover.at.point, goal), deepest)
}

// ---------------------------------------------------------------- one unit

#[test]
fn a_follower_goes_round_a_dear_area_and_keeps_out_of_it() {
    let area = rect(45, 45, 55, 55);
    for cost in [2000, 5000, 20_000] {
        let mesh = square_with(&[(area.to_vec(), ObstacleKind::Costly(cost))]);
        for (from, to, heading) in [(START, GOAL, Angle::ZERO), (GOAL, START, Angle::HALF)] {
            let path = mesh.find_path(from, to, 0).unwrap();
            assert!(path.points.len() > 2, "cost {cost}: {:?}", path.points);
            let (status, off, deepest) = driven(&mesh, path, heading, &area);
            assert_eq!(status, Status::Arrived, "cost {cost}");
            assert!(off <= 100, "cost {cost}: ended {off} mm from the goal");
            // Measured: it never goes inside at all. Were a corner passed by
            // a sight over any ground it would go 46 mm in, and were the
            // corner after it skipped by one it would go 4875 mm in, at every
            // cost. The bar is a little over what rounding allows.
            assert!(deepest <= 20, "cost {cost}: {deepest} mm inside the area");
        }
    }
}

#[test]
fn a_follower_that_could_cut_a_corner_over_dear_ground_goes_on_to_the_corner() {
    // A route round the area: the corner at (45, 45), the corner at (55, 45).
    let area = rect(45, 45, 55, 55);
    let points = vec![START, p(45 * M, 45 * M), p(55 * M, 45 * M), GOAL];
    let settings = FollowSettings::default();
    let level = square();
    let dear = square_with(&[(area.to_vec(), ObstacleKind::Costly(5000))]);

    // Skipping ahead. At the start the corner after the next, (55, 45), and the
    // goal, are in sight: over ordinary ground they are skipped, and over the
    // area, which the line to (55, 45) crosses, nothing is.
    for (mesh, expect) in [(&level, 3), (&dear, 1)] {
        let at = standing(mesh, START);
        assert!(mesh.line_of_sight(at, points[2]).is_some());
        let mut follow = Follow::through(points.clone());
        follow.update(mesh, &Mover::new(at, Angle::ZERO), &settings, 0);
        assert_eq!(follow.next_index(), expect);
    }

    // Passing a corner. 0.42 m from the corner at (45, 45), above and to the
    // left of it, the point after it is in sight, over the area. On a tick that
    // is not a sight check, so that nothing is skipped.
    let near = p(44_700, 45_300);
    for (mesh, expect) in [(&level, 2), (&dear, 1)] {
        let at = standing(mesh, near);
        assert!(mesh.line_of_sight(at, points[2]).is_some());
        let mut follow = Follow::through(points.clone());
        follow.update(mesh, &Mover::new(at, Angle::ZERO), &settings, 1);
        assert_eq!(follow.next_index(), expect);
    }

    // Standing on the area, a metre inside it: the unit sees the whole of the
    // area and the ordinary ground beyond, as it does where there is no area,
    // and cuts across, passing the corner at (45, 45) and skipping to the goal.
    let inside = p(46_000, 46_000);
    let at = standing(&dear, inside);
    assert_eq!(dear.cost_at(at), Some(5000));
    assert!(dear.line_of_sight(at, GOAL).is_some());
    for mesh in [&level, &dear] {
        let at = standing(mesh, inside);
        let mut follow = Follow::through(points.clone());
        follow.update(mesh, &Mover::new(at, Angle::ZERO), &settings, 0);
        assert_eq!(follow.next_index(), 3);
    }

    // A strip of cost with a block on it: the route turns at the corners of
    // the block, at (48, 40) and (52, 40), which are on the strip. A unit 0.42 m
    // from the first, below it and to the left, on the strip, sees the second
    // along the foot of the block, all on the strip, and passes the corner as
    // it does where there is no strip.
    let block = (rect(48, 40, 52, 60).to_vec(), ObstacleKind::Blocked);
    let level = square_with(std::slice::from_ref(&block));
    let strip = (rect(30, 0, 70, 100).to_vec(), ObstacleKind::Costly(5000));
    let dear = square_with(&[strip, block]);
    let points = vec![START, p(48 * M, 40 * M), p(52 * M, 40 * M), GOAL];
    let near = p(47_700, 39_700);
    assert_eq!(dear.cost_at(standing(&dear, near)), Some(5000));
    for mesh in [&level, &dear] {
        let at = standing(mesh, near);
        assert!(mesh.line_of_sight(at, points[2]).is_some());
        let mut follow = Follow::through(points.clone());
        follow.update(mesh, &Mover::new(at, Angle::ZERO), &settings, 1);
        assert_eq!(follow.next_index(), 2);
    }
}

#[test]
fn a_follower_on_dear_ground_sees_over_ground_no_dearer_than_where_it_stands() {
    let settings = FollowSettings::default();
    let next = |mesh: &NavMesh, at: Point, points: &[Point]| {
        let mut follow = Follow::through(points.to_vec());
        let at = standing(mesh, at);
        follow.update(mesh, &Mover::new(at, Angle::ZERO), &settings, 0);
        follow.next_index()
    };

    // A 4000 area of 20 m with an 8000 area of 6 m in the middle of it. A route
    // that turns at (65, 62) and (65, 38), and goes on to the goal.
    let outer = rect(40, 40, 60, 60);
    let inner = rect(47, 47, 53, 53);
    let nested = square_with(&[
        (outer.to_vec(), ObstacleKind::Costly(4000)),
        (inner.to_vec(), ObstacleKind::Costly(8000)),
    ]);
    let outer_only = square_with(&[(outer.to_vec(), ObstacleKind::Costly(4000))]);
    let level = square();
    let points = [START, p(65 * M, 62 * M), p(65 * M, 38 * M), GOAL];

    // In the 4000 ring, on the far side of the inner area from the corner after
    // the next: the line to it clips the inner area. Without the inner area the
    // unit sees it, and the goal after it (next is the goal's index, 3). With
    // it the unit sees neither, and steers for the corner it has.
    let ring = p(43 * M, 50 * M);
    assert_eq!(nested.cost_at(standing(&nested, ring)), Some(4000));
    assert!(
        nested
            .line_of_sight(standing(&nested, ring), points[2])
            .is_some()
    );
    assert_eq!(next(&level, ring, &points), 3);
    assert_eq!(next(&outer_only, ring, &points), 3);
    assert_eq!(next(&nested, ring, &points), 1);
    // From inside the 8000 area, everything on the way is no dearer than where
    // it stands: it sees the corner and the goal, and cuts across.
    let deep = p(50 * M, 50 * M);
    assert_eq!(nested.cost_at(standing(&nested, deep)), Some(8000));
    assert_eq!(next(&nested, deep, &points), 3);
    // From ordinary ground beside the outer area, it sees past the area to
    // neither: so it does not cut across it.
    let beside = p(30 * M, 50 * M);
    assert_eq!(next(&level, beside, &points), 3);
    assert_eq!(next(&outer_only, beside, &points), 1);
    assert_eq!(next(&nested, beside, &points), 1);

    // Two areas side by side, 2000 to the left of 5000, on a route that turns
    // at (70, 50), (70, 70) and goes on to the goal. A unit in the 2000 area
    // does not see (70, 70) across the 5000 one.
    let (cheap, dear) = (rect(40, 40, 50, 60), rect(50, 40, 60, 60));
    let sides = square_with(&[
        (cheap.to_vec(), ObstacleKind::Costly(2000)),
        (dear.to_vec(), ObstacleKind::Costly(5000)),
    ]);
    let points = [
        p(20 * M, 50 * M),
        p(70 * M, 50 * M),
        p(70 * M, 70 * M),
        GOAL,
    ];
    let on_cheap = p(45 * M, 50 * M);
    assert_eq!(sides.cost_at(standing(&sides, on_cheap)), Some(2000));
    assert!(
        sides
            .line_of_sight(standing(&sides, on_cheap), points[2])
            .is_some()
    );
    assert_eq!(next(&level, on_cheap, &points), 3);
    assert_eq!(next(&sides, on_cheap, &points), 1);
    // A unit in the 5000 area sees back across the 2000 one, and out of both:
    // where cost areas touch, it can cut across a cheaper one. This is the
    // limit of the rule: a route may have gone round the 2000 area.
    let points = [
        p(20 * M, 50 * M),
        p(70 * M, 50 * M),
        p(30 * M, 30 * M),
        GOAL,
    ];
    let on_dear = p(55 * M, 50 * M);
    assert_eq!(sides.cost_at(standing(&sides, on_dear)), Some(5000));
    assert!(
        sides
            .line_of_sight(standing(&sides, on_dear), points[2])
            .is_some()
    );
    assert_eq!(next(&level, on_dear, &points), 3);
    assert_eq!(next(&sides, on_dear, &points), 3);
}

#[test]
fn a_follower_crosses_a_strip_of_cost_that_it_cannot_go_round() {
    let strip = rect(45, 0, 55, 100);
    for cost in [1500, 8000, u16::MAX] {
        let mesh = square_with(&[(strip.to_vec(), ObstacleKind::Costly(cost))]);
        let path = mesh.find_path(START, GOAL, 0).unwrap();
        assert_eq!(path.points, [START, GOAL], "cost {cost}");
        let (status, off, deepest) = driven(&mesh, path, Angle::ZERO, &strip);
        assert_eq!(status, Status::Arrived, "cost {cost}");
        assert!(off <= 100, "cost {cost}: ended {off} mm from the goal");
        // It crossed: it went to the middle of the strip, 5 m in, or nearly.
        assert!(
            deepest >= 4500,
            "cost {cost}: {deepest} mm inside the strip"
        );
    }
}

#[test]
fn a_follower_turns_corners_that_lie_on_dear_ground_and_arrives() {
    // Two blocks in a wide strip of cost. A route that is taut round them
    // turns at their corners, which are on dear ground. A route that the mesh
    // finds bends at the border of the strip instead, so these are routes that
    // another planner could make, and `Follow::through` takes.
    let strip = rect(30, 0, 70, 100);
    let (above, below) = (rect(40, 30, 44, 70), rect(56, 30, 60, 70));
    for cost in [1500, 8000] {
        let mesh = square_with(&[
            (strip.to_vec(), ObstacleKind::Costly(cost)),
            (above.to_vec(), ObstacleKind::Blocked),
            (below.to_vec(), ObstacleKind::Blocked),
        ]);
        let routes = [
            // Over the top of one block and under the other.
            vec![
                START,
                p(40 * M, 70 * M),
                p(44 * M, 70 * M),
                p(56 * M, 30 * M),
                p(60 * M, 30 * M),
                GOAL,
            ],
            // The same back again.
            vec![
                GOAL,
                p(60 * M, 30 * M),
                p(56 * M, 30 * M),
                p(44 * M, 70 * M),
                p(40 * M, 70 * M),
                START,
            ],
            // Wholly in the strip, from one end of it to the other.
            vec![
                p(35 * M, 20 * M),
                p(40 * M, 70 * M),
                p(44 * M, 70 * M),
                p(56 * M, 30 * M),
                p(60 * M, 30 * M),
                p(65 * M, 80 * M),
            ],
        ];
        for points in routes {
            let goal = *points.last().unwrap();
            let corners = &points[1..points.len() - 1];
            assert!(corners.iter().all(|&q| inside_by(&strip, q) > 0));
            let at = standing(&mesh, points[0]);
            let length: i64 = points.windows(2).map(|leg| dist(leg[0], leg[1])).sum();
            let mut run = Drive::new(
                &mesh,
                at,
                Angle::ZERO,
                Follow::through(points.clone()),
                typical_limits(),
            );
            run.run((length / 250 + 300) as u32);
            assert_eq!(
                run.follow.status(),
                Status::Arrived,
                "cost {cost}: {points:?}"
            );
            assert!(
                dist(run.mover.at.point, goal) <= 100,
                "cost {cost}: {points:?}"
            );
        }

        // And the mesh's own routes, across the strip and past the blocks.
        for (from, to) in [(START, GOAL), (p(35 * M, 50 * M), p(65 * M, 50 * M))] {
            let path = mesh.find_path(from, to, 0).unwrap();
            check_route(&mesh, &path, from, to);
            let (status, off, _) = driven(&mesh, path.clone(), Angle::ZERO, &strip);
            assert_eq!(status, Status::Arrived, "cost {cost}: {:?}", path.points);
            assert!(off <= 100, "cost {cost}: ended {off} mm from the goal");
        }
    }
}

#[test]
fn a_follower_that_starts_inside_a_cost_area_arrives() {
    let area = rect(45, 45, 55, 55);
    let blocked = rect(60, 40, 64, 60);
    for cost in [1500, 5000] {
        let mesh = square_with(&[
            (area.to_vec(), ObstacleKind::Costly(cost)),
            (blocked.to_vec(), ObstacleKind::Blocked),
        ]);
        // Out of the area and across to the goal, round the wall on the way; and
        // from deep in the area, and from half a metre inside its edge.
        for from in [p(50 * M, 50 * M), p(45_500, 50 * M), p(54_500, 45_500)] {
            for to in [GOAL, p(20 * M, 20 * M), p(50 * M, 90 * M)] {
                let path = mesh.find_path(from, to, 0).unwrap();
                check_route(&mesh, &path, from, to);
                let (status, off, _) = driven(&mesh, path.clone(), Angle::ZERO, &area);
                assert_eq!(status, Status::Arrived, "cost {cost}: {:?}", path.points);
                assert!(off <= 100, "cost {cost}: ended {off} mm from {to:?}");
            }
        }
    }
}

#[test]
fn a_follower_whose_goal_is_inside_a_cost_area_arrives_on_the_goal() {
    let area = rect(45, 45, 55, 55);
    let blocked = rect(60, 40, 64, 60);
    for cost in [1500, 5000] {
        let mesh = square_with(&[
            (area.to_vec(), ObstacleKind::Costly(cost)),
            (blocked.to_vec(), ObstacleKind::Blocked),
        ]);
        for from in [
            START,
            p(80 * M, 50 * M),
            p(50 * M, 10 * M),
            p(50 * M, 90 * M),
        ] {
            for to in [p(50 * M, 50 * M), p(54_500, 54_500), p(45_500, 50 * M)] {
                let path = mesh.find_path(from, to, 0).unwrap();
                check_route(&mesh, &path, from, to);
                let (status, off, _) = driven(&mesh, path.clone(), Angle::ZERO, &area);
                assert_eq!(status, Status::Arrived, "cost {cost}: {:?}", path.points);
                assert!(off <= 100, "cost {cost}: ended {off} mm from {to:?}");
            }
        }
    }
}

// ----------------------------------------------------- random maps of cost

/// Followers on random maps of 20 by 14 cells with `dear` per cent of the free
/// cells laid as cost areas: 8 seeds, about 40 pairs of cells in one region a
/// map, each driven along its route. Returns how many pairs there were, and the
/// ones that did not arrive within 100 mm of the goal.
fn followers_on_cost_maps(base: usize, dear: usize) -> (usize, Vec<String>) {
    let (mut pairs, mut lost) = (0, Vec::new());
    for seed in 1..=8_u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let (map, mesh, _) = dear_cells(&mut rng, base + seed as usize, dear);
        let regions = map.regions();
        let free: Vec<usize> = (0..map.blocked.len())
            .filter(|&cell| !map.blocked[cell])
            .collect();
        for _ in 0..40 {
            let (from, to) = (free[rng.below(free.len())], free[rng.below(free.len())]);
            if from == to || regions[from] != regions[to] {
                continue;
            }
            let (start, goal) = (map.centre(from), map.centre(to));
            let path = mesh.find_path(start, goal, 0).unwrap();
            check_route(&mesh, &path, start, goal);
            let length = path.length();
            let points = path.points.clone();
            let mut run = Drive::along(&mesh, path, Angle::ZERO, typical_limits());
            // A tick of the top speed is 250 mm: the time it takes, and 300
            // ticks for turning, braking and rounding corners.
            run.run((length / 250 + 300) as u32);
            pairs += 1;
            let off = dist(run.mover.at.point, goal);
            if run.follow.status() != Status::Arrived || off > 100 {
                lost.push(format!(
                    "seed {seed}: {start:?} to {goal:?}, {:?} after {} ticks, {off} mm off, route {points:?}",
                    run.follow.status(),
                    run.tick,
                ));
            }
        }
    }
    (pairs, lost)
}

#[test]
fn followers_on_random_maps_with_a_fifth_of_the_cells_dear_all_arrive() {
    let (pairs, lost) = followers_on_cost_maps(4, 20);
    eprintln!("a fifth dear: {} of {pairs} arrived", pairs - lost.len());
    assert!(pairs > 250, "{pairs} pairs");
    assert!(
        lost.is_empty(),
        "{} of {pairs}:\n{}",
        lost.len(),
        lost.join("\n")
    );
}

#[test]
fn followers_on_random_maps_with_two_fifths_of_the_cells_dear_all_arrive() {
    let (pairs, lost) = followers_on_cost_maps(4, 40);
    eprintln!("two fifths dear: {} of {pairs} arrived", pairs - lost.len());
    assert!(pairs > 250, "{pairs} pairs");
    assert!(
        lost.is_empty(),
        "{} of {pairs}:\n{}",
        lost.len(),
        lost.join("\n")
    );
}

// ------------------------------------------------------------------ groups

/// A crowd on `mesh` with a unit of the typical limits at each of `places`.
fn crowd_at(mesh: &NavMesh, places: &[Point]) -> (Crowd, Vec<AgentId>) {
    let mut crowd = Crowd::new(CrowdSettings::default());
    let ids = places
        .iter()
        .map(|&place| {
            let spec = AgentSpec {
                layer: 0,
                limits: typical_limits(),
                weight: 1,
            };
            crowd.add(spec, standing(mesh, place), Angle::ZERO)
        })
        .collect();
    (crowd, ids)
}

/// Runs a crowd `ticks` ticks and records where each of `ids` was after each:
/// `seen[tick][member]`. Also says on which tick the group arrived, if it did.
fn run_group(
    mesh: &NavMesh,
    crowd: &mut Crowd,
    ids: &[AgentId],
    ticks: u32,
) -> (Vec<Vec<Point>>, Option<u32>) {
    let (mut seen, mut arrived) = (Vec::new(), None);
    let mut events = Vec::new();
    for tick in 0..ticks {
        crowd.tick(&[mesh], &mut events);
        seen.push(
            ids.iter()
                .map(|&id| crowd.agent(id).unwrap().at.point)
                .collect(),
        );
        if arrived.is_none() && events.iter().any(|e| matches!(e, Event::GroupArrived(_))) {
            arrived = Some(tick);
        }
    }
    (seen, arrived)
}

#[test]
fn a_member_that_sees_its_groups_route_across_a_cost_area_goes_round_it() {
    let area = rect(45, 45, 55, 55);
    let mesh = square_with(&[(area.to_vec(), ObstacleKind::Costly(5000))]);
    let goal = GOAL;
    // The route of the group is the first unit's, and goes round the area by
    // one side. The other unit stands on the other side of the area, where its
    // straight walk to the second point of the route is clear but crosses the
    // area.
    let route = mesh.find_path_toward(START, goal, 3000).unwrap();
    let ahead = route.points[1];
    assert!(route.points.len() > 2 && inside_by(&area, ahead) == 0);
    let across = p(50 * M, 50 * M + 2 * (50 * M - ahead.y));
    let there = standing(&mesh, across);
    assert!(mesh.line_of_sight(there, ahead).is_some());
    assert!(deep_inside(&area, p(50 * M, 50 * M)));

    let (mut crowd, ids) = crowd_at(&mesh, &[START, across]);
    let (_, spots) = send_group_to(&mesh, &mut crowd, &ids, goal, 1200).unwrap();
    assert_eq!(spots.len(), 2);
    let (seen, arrived) = run_group(&mesh, &mut crowd, &ids, 800);
    let deepest = |member: usize| {
        seen.iter()
            .map(|tick| inside_by(&area, tick[member]))
            .max()
            .unwrap()
    };
    assert!(arrived.is_some(), "the group did not arrive");
    assert!(deepest(0) <= 300, "the first went {} mm inside", deepest(0));
    assert!(
        deepest(1) <= 300,
        "the second went {} mm inside",
        deepest(1)
    );
}

#[test]
fn a_group_standing_in_a_cost_area_heads_for_its_route_and_not_for_its_start() {
    let area = rect(45, 45, 55, 55);
    for cost in [1500, 5000] {
        let mesh = square_with(&[(area.to_vec(), ObstacleKind::Costly(cost))]);
        // Four units on dear ground, each of which sees the goal, the route's
        // second point, out of the area over ground no dearer than where it
        // stands. The route is the first unit's, and starts where it stands. A
        // member that was sent to the start of the route first would walk to
        // it, and all of them would crowd on that one point.
        let places = [
            p(46 * M, 50 * M),
            p(50 * M, 46 * M),
            p(50 * M, 54 * M),
            p(53 * M, 50 * M),
        ];
        assert!(places.iter().all(|&q| deep_inside(&area, q)));
        let (mut crowd, ids) = crowd_at(&mesh, &places);
        send_group_to(&mesh, &mut crowd, &ids, p(80 * M, 50 * M), 1200).unwrap();
        for (member, &id) in ids.iter().enumerate() {
            let first = crowd.agent(id).unwrap().next_corner;
            assert_ne!(first, Some(places[0]), "cost {cost}: member {member}");
            assert!(first.is_some(), "cost {cost}: member {member}");
        }
        let (_, arrived) = run_group(&mesh, &mut crowd, &ids, 800);
        assert!(arrived.is_some(), "cost {cost}: the group did not arrive");
    }
}

#[test]
fn a_group_in_a_line_sent_into_a_cost_area_arrives_whole() {
    // Four members in a line, 1.2 m apart, sent to the middle of a 10 m cost
    // area: the spot of one of them is the goal itself. Members that did not
    // skip the goal by sight, because they stood on dear ground and saw nothing,
    // went through it on the way to their spots, and the one that was in place
    // on it held up the next: it ended `Stalled`, 171 mm short of its spot.
    let area = rect(45, 45, 55, 55);
    for cost in [1500, 5000] {
        let mesh = square_with(&[(area.to_vec(), ObstacleKind::Costly(cost))]);
        let places = [
            p(20 * M, 48 * M),
            p(20 * M, 50 * M),
            p(20 * M, 52 * M),
            p(22 * M, 50 * M),
        ];
        let (mut crowd, ids) = crowd_at(&mesh, &places);
        let (_, spots) = send_group_to(&mesh, &mut crowd, &ids, p(50 * M, 50 * M), 1200).unwrap();
        assert!(spots.contains(&p(50 * M, 50 * M)));
        assert!(spots.iter().all(|&spot| inside_by(&area, spot) > 0));
        let (seen, arrived) = run_group(&mesh, &mut crowd, &ids, 1000);
        assert!(arrived.is_some(), "cost {cost}: the group did not arrive");
        let last = &seen[seen.len() - 1];
        for (member, &spot) in spots.iter().enumerate() {
            let off = dist(last[member], spot);
            assert!(
                off <= 50,
                "cost {cost}: member {member} is {off} mm off its spot"
            );
        }
    }
}

/// Groups of eight on random maps of 20 by 14 cells with `dear` per cent of the
/// free cells laid as cost areas: 8 seeds, 4 groups a map, each of the eight
/// units nearest to a cell, sent as one group to a cell more than 6 m off in
/// the same region, and run for 1500 ticks. Returns how many groups there
/// were, how many arrived whole, how many units arrived, and how many events
/// of a unit stalled there were.
fn groups_on_cost_maps(base: usize, dear: usize) -> (usize, usize, usize, usize) {
    let (mut groups, mut whole, mut arrived, mut stalled) = (0, 0, 0, 0);
    for seed in 1..=8_u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let (map, mesh, _) = dear_cells(&mut rng, base + seed as usize, dear);
        let regions = map.regions();
        let free: Vec<usize> = (0..map.blocked.len())
            .filter(|&cell| !map.blocked[cell])
            .collect();
        for _ in 0..4 {
            let home = free[rng.below(free.len())];
            let near: Vec<usize> = free
                .iter()
                .copied()
                .filter(|&cell| {
                    regions[cell] == regions[home]
                        && dist(map.centre(cell), map.centre(home)) <= 3000
                })
                .collect();
            let goal = (0..200).map(|_| free[rng.below(free.len())]).find(|&cell| {
                regions[cell] == regions[home] && dist(map.centre(cell), map.centre(home)) > 6000
            });
            let (true, Some(goal)) = (near.len() >= 8, goal) else {
                continue;
            };
            let places: Vec<Point> = near[..8].iter().map(|&cell| map.centre(cell)).collect();
            let (mut crowd, ids) = crowd_at(&mesh, &places);
            if send_group_to(&mesh, &mut crowd, &ids, map.centre(goal), 1200).is_none() {
                continue;
            }
            groups += 1;
            let mut events = Vec::new();
            let mut done = false;
            for _ in 0..1500 {
                crowd.tick(&[&mesh], &mut events);
                for event in &events {
                    match event {
                        Event::GroupArrived(_) => done = true,
                        Event::Arrived(_) => arrived += 1,
                        Event::Stalled(_) => stalled += 1,
                        _ => {}
                    }
                }
            }
            whole += usize::from(done);
        }
    }
    (groups, whole, arrived, stalled)
}

#[test]
fn groups_on_random_maps_with_dear_cells_mostly_arrive() {
    // Groups of eight, sent over maps where a fifth or two fifths of the cells
    // are dear, and in mazes with a fifth: most of the units arrive, and the
    // rest are held up by the units in their places, as they are where nothing
    // is dear (see Limits). The floors are a little under what was measured,
    // so that this fails if the units that arrive grow fewer.
    for (label, base, dear, floor) in [
        ("open, a fifth dear", 4, 20, 75),
        ("open, two fifths dear", 4, 40, 70),
        ("mazes, a fifth dear", 20, 20, 55),
    ] {
        let (groups, whole, arrived, stalled) = groups_on_cost_maps(base, dear);
        eprintln!(
            "{label}: {groups} groups, {whole} whole, {arrived} of {} units arrived, {stalled} stalls",
            8 * groups
        );
        assert!(groups >= 25, "{label}: {groups} groups");
        assert!(
            arrived * 100 >= 8 * groups * floor,
            "{label}: {arrived} of {} units arrived",
            8 * groups
        );
    }
}

// ------------------------------------------------------------------ crowds

/// Two parties of three cross head on, on open ground 30 by 12 m, with
/// `obstacles` laid first. A seventh unit starts in the middle and is sent to
/// the far corner.
fn crossing(obstacles: Vec<(Vec<Point>, ObstacleKind)>) -> Scenario {
    let mut marks = Vec::new();
    for k in 0..3_usize {
        marks.push(((b'a' + k as u8) as char, 2, 5 + k));
        marks.push(((b'A' + k as u8) as char, 27, 5 + k));
        marks.push(((b'd' + k as u8) as char, 27, 8 + k));
        marks.push(((b'D' + k as u8) as char, 2, 8 + k));
    }
    marks.push(('g', 15, 6));
    marks.push(('G', 27, 11));
    let config = Config {
        obstacles,
        ..Config::default()
    };
    Scenario::on_open_ground(30, 12, &marks, config)
}

/// The same, with a cost area of 6 m by 4 m between the parties, that the units
/// go round, above or below. The seventh unit starts inside it.
fn cost_crowd(cost: u16) -> Scenario {
    crossing(vec![(
        rect(12, 4, 18, 8).to_vec(),
        ObstacleKind::Costly(cost),
    )])
}

#[test]
fn parties_crossing_a_map_with_a_cost_area_arrive_and_the_run_is_the_same_twice() {
    let area = rect(12, 4, 18, 8);
    for cost in [2000, 5000] {
        let mut run = cost_crowd(cost);
        let units = run.units.len();
        assert_eq!(units, 7);
        let inside = run.unit('g');
        run.run(500);
        for unit in 0..units {
            let arrived = run.arrival_tick(unit);
            run.require(arrived.is_some(), || format!("unit {unit} never arrived"));
            // The units that cross keep out of the area but for what avoidance
            // pushes them: 400 mm the furthest, where a unit that cuts the
            // corner of the area goes 2 m in. The seventh starts inside.
            let deepest = run
                .trace
                .iter()
                .map(|tick| inside_by(&area, tick[unit].at.point))
                .max()
                .unwrap();
            run.require(unit == inside || deepest <= 600, || {
                format!("unit {unit} went {deepest} mm inside the area")
            });
        }
        let calls = run
            .events
            .iter()
            .filter(|(_, event)| matches!(event, Event::NeedsRoute(_) | Event::Stalled(_)))
            .count();
        assert_eq!(calls, 0, "cost {cost}");
        // The one that started inside is out of the area at the end, on its goal.
        assert_eq!(inside_by(&area, run.at(inside)), 0);
        assert!(dist(run.at(inside), run.units[inside].goal.unwrap()) <= 150);

        // The same again, built a second time.
        let mut again = cost_crowd(cost);
        again.run(500);
        assert_eq!(run.trace, again.trace, "cost {cost}");
        assert_eq!(run.events, again.events, "cost {cost}");
    }
}

#[test]
fn a_group_sent_to_a_goal_inside_a_cost_area_arrives_on_its_spots() {
    let area = rect(45, 45, 55, 55);
    for cost in [1500, 5000] {
        let mesh = square_with(&[(area.to_vec(), ObstacleKind::Costly(cost))]);
        let places = [
            p(20 * M, 47 * M),
            p(20 * M, 53 * M),
            p(24 * M, 44 * M),
            p(22 * M, 56 * M),
        ];
        let (mut crowd, ids) = crowd_at(&mesh, &places);
        let (_, spots) = send_group_to(&mesh, &mut crowd, &ids, p(50 * M, 50 * M), 1200).unwrap();
        // The spots are on dear ground, round a goal in the middle of the area.
        assert!(spots.iter().all(|&spot| inside_by(&area, spot) > 0));
        let (seen, arrived) = run_group(&mesh, &mut crowd, &ids, 1000);
        assert!(arrived.is_some(), "cost {cost}: the group did not arrive");
        // Each is on its spot, or near it: a member that was in place gives way
        // to those that came after it, as any unit at rest does.
        let last = &seen[seen.len() - 1];
        for (member, &spot) in spots.iter().enumerate() {
            let off = dist(last[member], spot);
            assert!(
                off <= 400,
                "cost {cost}: member {member} is {off} mm off its spot"
            );
        }
    }
}

// ------------------------------------------------------- the crowd's walls

/// The stretches of wall in `walls`, each as the line it lies on (which way it
/// runs, and where) and the least and the most of it along that line, with those
/// that touch or overlap joined: the same ground of wall whatever way it was cut
/// into stretches. Only for walls that run along an axis.
fn stretches(walls: &[(Point, Point)]) -> Vec<(bool, i32, i32, i32)> {
    let mut found: Vec<(bool, i32, i32, i32)> = walls
        .iter()
        .map(|&(a, b)| {
            assert!(
                a.x == b.x || a.y == b.y,
                "{a:?} to {b:?} is not along an axis"
            );
            if a.y == b.y {
                (true, a.y, a.x.min(b.x), a.x.max(b.x))
            } else {
                (false, a.x, a.y.min(b.y), a.y.max(b.y))
            }
        })
        .collect();
    found.sort_unstable();
    let mut joined: Vec<(bool, i32, i32, i32)> = Vec::new();
    for stretch in found {
        match joined.last_mut() {
            Some(last) if last.0 == stretch.0 && last.1 == stretch.1 && stretch.2 <= last.3 => {
                last.3 = last.3.max(stretch.3);
            }
            _ => joined.push(stretch),
        }
    }
    joined
}

#[test]
fn a_cost_area_cuts_the_walls_beside_it_but_adds_none_and_takes_none_away() {
    // What a crowd keeps between ticks that depends on how the ground is cut is
    // each unit's list of the walls round it. A cost area takes no ground away
    // and joins up with the ground beside it, so no wall is made or lost; but a
    // wall that runs along it is cut in two at its border, and a list that was
    // fetched before is not the list that is fetched after, and is not
    // fetched again until the crowd is told (`obstacles_changed`) or the unit
    // has gone a quarter of the reach, or `wall_refresh` ticks have passed.
    let map = Map::drawn(&[
        "..........",
        "..#...#...",
        "..#.......",
        "......#...",
        "..........",
    ]);
    let areas = [
        // Against the wall along the top of the map, and past its end.
        (rect(3, 4, 8, 8), 3000),
        // Over the end of a wall of blocked cells and the ground beside it.
        (rect(1, 0, 4, 3), 1500),
        // Across the map, from one wall to the other, over a column of blocked cells.
        (rect(5, -1, 7, 6), u16::MAX),
        // Wholly inside the ground, touching no wall.
        (rect(8, 1, 9, 2), 2000),
    ];
    let mut mesh = map.navmesh();
    let at = standing(&mesh, map.centre(0));
    let reach = 100 * M;
    let mut cut_again = 0;
    let mut walls = mesh.walls_near(at, reach);
    for (area, cost) in areas {
        let before = walls;
        mesh.add_obstacle(&area, ObstacleKind::Costly(cost))
            .unwrap();
        walls = mesh.walls_near(at, reach);
        // The same stretches of wall, whatever the list says.
        assert_eq!(stretches(&before), stretches(&walls), "area {area:?}");
        cut_again += usize::from(before != walls);
    }
    // Some of the areas changed the list: it was not a list that a unit
    // that fetched it before would still have.
    assert!(
        cut_again >= 3,
        "{cut_again} of the areas changed the list of walls"
    );

    // Lifted again, the list is as it was.
    let first = map.navmesh().walls_near(at, reach);
    let mut lifted = map.navmesh();
    let ids: Vec<ObstacleId> = areas
        .iter()
        .map(|&(area, cost)| {
            lifted
                .add_obstacle(&area, ObstacleKind::Costly(cost))
                .unwrap()
        })
        .collect();
    assert_ne!(lifted.walls_near(at, reach), first);
    ids.iter()
        .for_each(|&id| assert!(lifted.remove_obstacle(id)));
    assert_eq!(lifted.walls_near(at, reach), first);
}

/// The crossing parties on open ground, with the area of `cost_crowd` laid on
/// the mesh after `before` ticks, after telling the crowd or not, and run on to
/// tick 400.
fn area_laid_mid_run(before: u64, tell: bool) -> Scenario {
    let mut run = crossing(Vec::new());
    run.run(before);
    let area = rect(12, 4, 18, 8);
    if tell {
        run.lay(&area, ObstacleKind::Costly(2000));
    } else {
        run.mesh
            .add_obstacle(&area, ObstacleKind::Costly(2000))
            .unwrap();
    }
    run.run(400 - before);
    run
}

#[test]
fn a_cost_area_laid_during_a_run_and_told_to_the_crowd_leaves_every_unit_arriving() {
    // The units were sent over open ground, and keep their routes: the area
    // does not stop them or send them for a new route. What it changes is what
    // they read from now on: their followers' sight and the cut walls.
    for before in [0, 30, 60] {
        let run = area_laid_mid_run(before, true);
        for unit in 0..run.units.len() {
            run.require(run.arrival_tick(unit).is_some(), || {
                format!("laid at tick {before}: unit {unit} never arrived")
            });
        }
        let calls = run
            .events
            .iter()
            .filter(|(_, event)| matches!(event, Event::NeedsRoute(_) | Event::Stalled(_)))
            .count();
        assert_eq!(calls, 0, "laid at tick {before}");
        let again = area_laid_mid_run(before, true);
        assert_eq!(run.trace, again.trace, "laid at tick {before}");
        assert_eq!(run.events, again.events, "laid at tick {before}");
    }
}

#[test]
fn a_crowd_that_is_not_told_of_a_cost_area_laid_during_a_run_still_runs_the_same_twice() {
    // The call is still to be made (see the walls above): a crowd that is not
    // told keeps the walls it fetched before, and fetches them again by its own
    // schedule, the same one each time. This is only that such a run is
    // deterministic and that its units arrive; it does not say that the call
    // may be left out.
    for before in [0, 30, 60] {
        let run = area_laid_mid_run(before, false);
        let again = area_laid_mid_run(before, false);
        assert_eq!(run.trace, again.trace, "laid at tick {before}");
        assert_eq!(run.events, again.events, "laid at tick {before}");
        for unit in 0..run.units.len() {
            assert!(
                run.arrival_tick(unit).is_some(),
                "laid at tick {before}: unit {unit}"
            );
        }
    }
}
