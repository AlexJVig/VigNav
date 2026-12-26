//! Moving over the ground: angles, limits, straight walks that stop at walls,
//! sliding along them, the walls round a point, and one unit's steps.

use super::support::*;

const TURN: f64 = 4_294_967_296.0;

/// Radians, for checking angles against `f64`.
fn radians(angle: Angle) -> f64 {
    f64::from(angle.0) / TURN * std::f64::consts::TAU
}

/// The distance between two points as `f64`, for checks only.
fn gap(a: Point, b: Point) -> f64 {
    (f64::from(a.x) - f64::from(b.x)).hypot(f64::from(a.y) - f64::from(b.y))
}

/// How far `q` is from the straight line through `a` and `b`, in millimetres.
fn off_line(a: Point, b: Point, q: Point) -> f64 {
    cross(a, b, q) as f64 / gap(a, b).max(1.0)
}

fn on(poly: PolyId, point: Point) -> Location {
    Location { poly, point }
}

// ---------------------------------------------------------------- angles

#[test]
fn the_axes_and_diagonals_are_exact() {
    assert_eq!(Angle::of(1, 0), Some(Angle::ZERO));
    assert_eq!(Angle::of(0, 1), Some(Angle::QUARTER));
    assert_eq!(Angle::of(-1, 0), Some(Angle::HALF));
    assert_eq!(Angle::of(0, -1), Some(Angle::HALF + Angle::QUARTER));
    assert_eq!(Angle::of(0, 0), None);
    for (dx, dy, eighths) in [(1, 1, 1), (-1, 1, 3), (-1, -1, 5), (1, -1, 7)] {
        for scale in [1, 3, 1000, 1 << 40] {
            assert_eq!(
                Angle::of(dx * scale, dy * scale),
                Some(Angle(eighths << 29)),
                "({dx}, {dy}) x {scale}"
            );
        }
    }
    let one = Angle::UNIT as i32;
    assert_eq!(Angle::ZERO.unit(), (one, 0));
    assert_eq!(Angle::QUARTER.unit(), (0, one));
    assert_eq!(Angle::HALF.unit(), (-one, 0));
    assert_eq!((Angle::HALF + Angle::QUARTER).unit(), (0, -one));
}

#[test]
fn all_eight_octants_agree_with_atan2() {
    // One direction well inside each octant, and its mirror images.
    for (dx, dy) in [(1000_i64, 380), (380, 1000), (-380, 1000), (-1000, 380)] {
        for (sx, sy) in [(1, 1), (1, -1), (-1, 1), (-1, -1)] {
            let (x, y) = (dx * sx, dy * sy);
            let found = Angle::of(x, y).unwrap();
            let exact = (y as f64).atan2(x as f64).rem_euclid(std::f64::consts::TAU);
            let off = (radians(found) - exact + 3.0 * std::f64::consts::PI)
                .rem_euclid(std::f64::consts::TAU)
                - std::f64::consts::PI;
            // The sine table is good to 4 parts in 10^7.
            assert!(off.abs() < 1e-6, "({x}, {y}) is {found:?}, off by {off}");
        }
    }
}

#[test]
fn of_finds_the_angle_a_unit_vector_came_from() {
    let mut worst = 0;
    for k in 0..6_000_u32 {
        let angle = Angle(k.wrapping_mul(715_827).wrapping_add(k >> 3));
        let (cos, sin) = angle.unit();
        let back = Angle::of(i64::from(cos), i64::from(sin)).unwrap();
        worst = worst.max(angle.between(back).abs());
        // Scaled up or down, the direction is the same.
        let small = Angle::of(i64::from(cos) >> 12, i64::from(sin) >> 12).unwrap();
        assert!(angle.between(small).abs() < 1 << 13, "{angle:?}");
    }
    assert!(worst <= 8, "worst error {worst}");
}

#[test]
fn between_and_turn_toward_take_the_short_way() {
    let ten = Angle(10);
    let back = Angle(u32::MAX - 9);
    assert_eq!(ten.between(back), -20);
    assert_eq!(back.between(ten), 20);
    assert_eq!(Angle::ZERO.between(Angle::QUARTER), 1 << 30);
    assert_eq!(Angle::QUARTER.between(Angle::ZERO), -(1 << 30));
    // Exactly opposite is clockwise, whichever way round.
    let half = -(1_i64 << 31);
    assert_eq!(Angle::ZERO.between(Angle::HALF), half);
    assert_eq!(Angle::HALF.between(Angle::ZERO), half);
    assert_eq!(ten.between(ten + Angle::HALF), half);

    let most = Angle(1000);
    assert_eq!(ten.turn_toward(Angle(500), most), Angle(500));
    assert_eq!(ten.turn_toward(Angle(5000), most), Angle(1010));
    assert_eq!(ten.turn_toward(Angle(u32::MAX - 4000), most), ten - most);
    assert_eq!(Angle::ZERO.turn_toward(Angle::HALF, most), -most);
    assert_eq!(Angle(5).turn_toward(Angle::HALF, Angle::HALF), Angle::HALF);
    assert_eq!(Angle(5).turn_toward(Angle(9), Angle::ZERO), Angle(5));
    // Never more than the limit, whatever the angles.
    for k in 0..2_000_u32 {
        let (from, to) = (
            Angle(k.wrapping_mul(2_654_435_761)),
            Angle(k.wrapping_mul(40_503)),
        );
        let turned = from.turn_toward(to, most);
        assert!(from.between(turned).abs() <= 1000);
        assert!(turned.between(to).abs() <= from.between(to).abs());
    }
}

#[test]
fn milliradians_become_angles() {
    let exact = |mrad: i64| {
        let turns = mrad as f64 / 1000.0 / std::f64::consts::TAU;
        (turns.rem_euclid(1.0) * TURN).round()
    };
    for mrad in [
        0_i64, 1, 1000, 1571, 3142, 6283, 6284, 25_000, -1, -1571, -6283, 987_654,
    ] {
        let got = f64::from(Angle::from_milliradians(mrad).0);
        let off = (got - exact(mrad) + 1.5 * TURN).rem_euclid(TURN) - TURN / 2.0;
        assert!(off.abs() <= 1.0, "{mrad} mrad: {got}");
    }
    // A negative angle is the same as the positive one a turn on.
    assert_eq!(
        Angle::from_milliradians(-1000),
        -Angle::from_milliradians(1000)
    );
}

// ----------------------------------------------------------- kinematics

#[test]
fn limits_come_from_per_second_values() {
    let limits = Kinematics::per_second(500, 2000, 1000, 2000, 6000, 20);
    assert_eq!(limits.radius, 500);
    // 2000 mm/s is 100 mm a tick at 20 ticks a second.
    assert_eq!(limits.top_speed, 100_000);
    // 1000 mm/s² is 2.5 mm/s every tick, and 2000 mm/s² is 5.
    assert_eq!(limits.accel, 2500);
    assert_eq!(limits.brake, 5000);
    // 6 rad/s is 0.3 rad a tick.
    let turn = 0.3 / std::f64::consts::TAU * TURN;
    assert!((f64::from(limits.turn.0) - turn).abs() <= 1.0);

    // Halves round up, and nothing is lost to a rounded intermediate.
    let slow = Kinematics::per_second(0, 1, 1, 1, 1, 20);
    assert_eq!((slow.top_speed, slow.accel, slow.brake), (50, 3, 3));
    let at_30 = Kinematics::per_second(0, 1000, 1000, 1000, 1000, 30);
    assert_eq!((at_30.top_speed, at_30.accel), (33_333, 1111));
    let exact = 1.0 / 30.0 / std::f64::consts::TAU * TURN;
    assert!((f64::from(at_30.turn.0) - exact).abs() <= 1.0);

    // Absurd rates stop at a half turn; absurd speeds at what a `u32` holds.
    let wild = Kinematics::per_second(0, u32::MAX, u32::MAX, u32::MAX, u32::MAX, 1);
    assert_eq!(wild.turn, Angle::HALF);
    assert_eq!(wild.top_speed, u32::MAX);
    let still = Kinematics::per_second(0, 0, 0, 0, 0, 20);
    assert_eq!((still.top_speed, still.turn), (0, Angle::ZERO));
}

#[test]
fn velocities_are_exact_along_the_axes() {
    assert_eq!(
        Velocity::of(Angle::ZERO, 100_000),
        Velocity { x: 100_000, y: 0 }
    );
    assert_eq!(Velocity::of(Angle::QUARTER, 7), Velocity { x: 0, y: 7 });
    assert_eq!(Velocity::of(Angle::HALF, 7), Velocity { x: -7, y: 0 });
    assert_eq!(
        Velocity::of(-Angle::QUARTER, 1_000_000),
        Velocity {
            x: 0,
            y: -1_000_000
        }
    );
    assert_eq!(Velocity::of(Angle(12345), 0), Velocity::ZERO);
    assert_eq!(Velocity::ZERO.speed(), 0);
    assert_eq!(Velocity { x: 3000, y: -4000 }.speed(), 5000);
    assert_eq!(
        Velocity {
            x: i32::MIN,
            y: i32::MIN
        }
        .speed(),
        3_037_000_499
    );
    // On the diagonal each axis is speed / sqrt 2.
    let diagonal = Velocity::of(Angle(1 << 29), 100_000);
    assert!((diagonal.x - 70_711).abs() <= 1 && diagonal.x == diagonal.y);
    // Speed and direction come back out, to within the rounding.
    for k in 0..2_000_u32 {
        let (angle, speed) = (Angle(k.wrapping_mul(2_147_483)), 1000 + k * 997);
        let v = Velocity::of(angle, speed);
        assert!(v.speed().abs_diff(speed) <= 2, "{angle:?} {speed}");
    }
}

// ------------------------------------------------------------------ cast

#[test]
fn a_move_past_the_tip_of_a_wedge_of_ground_does_not_leave_the_ground() {
    // Two blocks whose facing sides close on each other, with between them a
    // wedge of ground 2 mm wide at the west that ends in a point at about
    // x = 6.7 m. East of that there is no ground for 1.4 m either way.
    let low = [p(2 * M, M), p(16 * M, M), p(16 * M, 4300), p(2 * M, 5 * M)];
    let high = [
        p(2 * M, 5002),
        p(16 * M, 4296),
        p(16 * M, 9 * M),
        p(2 * M, 9 * M),
    ];
    let mut mesh = field();
    for shape in [&low, &high] {
        mesh.add_obstacle(shape, ObstacleKind::Blocked).unwrap();
    }
    // A unit a hair off the wedge, near its point, moved on along it.
    let from = mesh.nearest(p(6 * M, 4800), 0).unwrap();
    for to in [p(11 * M, 4552), p(11 * M, 4549)] {
        let end = mesh.move_along(from, to).point;
        assert!(mesh.nearest(end, 2).is_some(), "{end:?}");
        assert!(end.x < 6_700, "{end:?}");
        let hit = mesh.cast(from, to).unwrap_err().at.point;
        assert!(mesh.nearest(hit, 2).is_some(), "{hit:?}");
    }
}

#[test]
fn a_move_does_not_end_where_there_is_no_ground() {
    // Two blocks with sides on one line, 1 mm past an edge of the mesh, and
    // the one on the right open below it: a strip of ground 1 mm high whose
    // end is a sharp point. A line that just misses the point passes out by
    // the line of the strip's long side, 2 mm beyond it, and the slide from
    // there went a millimetre further.
    let v = [
        p(0, 0),
        p(20 * M, 0),
        p(20 * M, 20 * M),
        p(0, 20 * M),
        p(20 * M, 40 * M),
        p(0, 40 * M),
    ];
    let mut mesh = NavMesh::from_polygons(&v, &[[0, 1, 2, 3], [3, 2, 4, 5]]).unwrap();
    let low = [
        p(12_240, 16_270),
        p(17_525, 16_270),
        p(17_525, 20_001),
        p(12_240, 20_001),
    ];
    let high = [
        p(14_471, 20_001),
        p(22_012, 20_001),
        p(22_011, 25_033),
        p(14_470, 25_032),
    ];
    for shape in [&low, &high] {
        mesh.add_obstacle(shape, ObstacleKind::Blocked).unwrap();
    }
    let from = mesh.nearest(p(17_525, 20 * M), 0).unwrap();
    let end = mesh.move_along(from, p(17_485, 20_016));
    assert!(mesh.nearest(end.point, 2).is_some(), "{:?}", end.point);
    // A unit there can go on.
    let on = mesh.move_along(end, p(end.point.x + 1000, end.point.y));
    assert_ne!(on.point, end.point);
}

#[test]
fn a_clear_line_reaches_its_end() {
    let mesh = l_shape();
    let from = on(A, p(100, 500));
    let to = p(1900, 500);
    assert_eq!(mesh.cast(from, to), Ok(on(B, to)));
    // Standing still, and a step within the polygon.
    assert_eq!(mesh.cast(from, from.point), Ok(from));
    assert_eq!(mesh.cast(from, p(900, 500)), Ok(on(A, p(900, 500))));
    // Along an edge of the mesh, and into a corner of it.
    assert_eq!(mesh.cast(on(A, p(0, 0)), p(1000, 0)), Ok(on(A, p(1000, 0))));
    assert_eq!(mesh.cast(on(A, p(0, 0)), p(2000, 0)), Ok(on(B, p(2000, 0))));
    // Past a corner it only touches.
    let touch = mesh.cast(on(A, p(0, 0)), p(2000, 2000));
    assert_eq!(touch, Ok(on(C, p(2000, 2000))));
}

#[test]
fn a_line_stops_where_it_leaves_the_mesh() {
    // The edge of the mesh, from one polygon.
    let field = field();
    let from = on(PolyId(0), p(5 * M, 5 * M));
    assert_eq!(
        field.cast(from, p(25 * M, 5 * M)),
        Err(Hit {
            at: on(PolyId(0), p(20 * M, 5 * M)),
            wall: (p(20 * M, 0), p(20 * M, 20 * M)),
        })
    );
    // The other three sides, from the middle outwards. A wall always has
    // the ground on its left.
    let middle = on(PolyId(0), p(10 * M, 10 * M));
    let sides = [
        (p(10 * M, -5 * M), p(10 * M, 0), (p(0, 0), p(20 * M, 0))),
        (
            p(40 * M, 10 * M),
            p(20 * M, 10 * M),
            (p(20 * M, 0), p(20 * M, 20 * M)),
        ),
        (
            p(10 * M, 30 * M),
            p(10 * M, 20 * M),
            (p(20 * M, 20 * M), p(0, 20 * M)),
        ),
        (p(-10 * M, 10 * M), p(0, 10 * M), (p(0, 20 * M), p(0, 0))),
    ];
    for (to, at, wall) in sides {
        assert_eq!(
            field.cast(middle, to),
            Err(Hit {
                at: on(PolyId(0), at),
                wall
            })
        );
    }

    // Round the inner corner of the L: the line leaves A through its top
    // edge, a tenth of the way along.
    let mesh = l_shape();
    let hit = mesh.cast(on(A, p(500, 900)), p(1100, 1900)).unwrap_err();
    assert_eq!(hit.at, on(A, p(560, 1000)));
    assert_eq!(hit.wall, (p(M, M), p(0, M)));
    // A line that runs out of the mesh over two polygons stops in the second.
    let hit = mesh.cast(on(A, p(100, 500)), p(2500, 500)).unwrap_err();
    assert_eq!(hit.at, on(B, p(2000, 500)));
    assert_eq!(hit.wall, (p(2000, 0), p(2000, M)));
}

#[test]
fn a_hit_is_rounded_to_the_nearest_millimetre() {
    let mesh = field();
    let from = on(PolyId(0), p(M, M));
    // 3 m up for each 29 m along, from 1 m: it meets the wall at x = 20 m,
    // 19 m along, which is 1.965517 m up the way: 2965.517 mm, so 2966.
    let hit = mesh.cast(from, p(30 * M, 4 * M)).unwrap_err();
    assert_eq!(hit.at.point, p(20 * M, 2966));
    // 7 m up for each 29 m along: 4586.207 mm up, so 5586.207 mm: 5586.
    let hit = mesh.cast(from, p(30 * M, 8 * M)).unwrap_err();
    assert_eq!(hit.at.point, p(20 * M, 5586));
    // Down and to the left, a half rounds up: 1 m back along x is 0.5 m
    // down, to y = 9.5 m + 0.5 mm.
    let from = on(PolyId(0), p(10 * M, 10 * M));
    let hit = mesh.cast(from, p(-10 * M, 9 * M + 1)).unwrap_err();
    assert_eq!(hit.at.point, p(0, 9 * M + 1 + 1000 - 500));
}

#[test]
fn a_line_that_cannot_start_stays_where_it_is() {
    let mesh = field();
    let far = p(30 * M, 30 * M);
    let stay = |at: Location| Hit {
        at,
        wall: (at.point, at.point),
    };
    // From off the ground.
    let off = on(PolyId(0), far);
    assert_eq!(mesh.cast(off, p(M, M)), Err(stay(off)));
    // From a polygon that does not exist.
    let none = on(PolyId(7), p(M, M));
    assert_eq!(mesh.cast(none, p(2 * M, M)), Err(stay(none)));
    // To somewhere out of range.
    let here = on(PolyId(0), p(M, M));
    assert_eq!(mesh.cast(here, p(i32::MAX, 0)), Err(stay(here)));
    // From inside an obstacle.
    let mut mesh = field();
    mesh.add_obstacle(&rect(8, 8, 12, 12), ObstacleKind::Blocked)
        .unwrap();
    let inside = on(PolyId(0), p(10 * M, 10 * M));
    assert_eq!(mesh.cast(inside, p(M, M)), Err(stay(inside)));
    assert_eq!(mesh.move_along(inside, p(M, M)), inside);
    assert_eq!(mesh.move_along(off, p(M, M)), off);
}

#[test]
fn a_line_hits_the_face_of_a_block_at_a_known_point() {
    let map = Map::drawn(&["........", "..###...", "a.###..A", "........"]);
    // The block is 3 m wide and 2 m tall, with its lower left corner at (2 m, 1 m).
    let (start, goal) = (map.at('a'), map.at('A'));
    assert_eq!((start, goal), (p(500, 1500), p(7500, 1500)));
    for mesh in [map.navmesh(), map.mesh_with_obstacles()] {
        let from = standing(&mesh, start);
        let hit = mesh.cast(from, goal).unwrap_err();
        assert_eq!(hit.at.point, p(2000, 1500));
        // The wall runs up the face with the ground to its left, to the west.
        let (a, b) = hit.wall;
        assert!(a.x == 2000 && b.x == 2000 && a.y < b.y, "{:?}", hit.wall);
        assert!(a.y <= 1500 && b.y >= 1500);

        // The other way, onto the east face.
        let from = standing(&mesh, goal);
        let hit = mesh.cast(from, start).unwrap_err();
        assert_eq!(hit.at.point, p(5000, 1500));
        let (a, b) = hit.wall;
        assert!(a.x == 5000 && b.x == 5000 && a.y > b.y, "{:?}", hit.wall);

        // Above the block, and below it, the way is clear.
        let up = standing(&mesh, p(500, 3500));
        assert!(mesh.cast(up, p(7500, 3500)).is_ok());
        let down = standing(&mesh, p(500, 500));
        assert!(mesh.cast(down, p(7500, 500)).is_ok());
        // Along the top of the block, touching it.
        let along = standing(&mesh, p(500, 3000));
        assert!(mesh.cast(along, p(7500, 3000)).is_ok());
        // At an angle onto the top face: 1 m up for each 3 m along.
        let slope = standing(&mesh, p(500, 4000));
        let hit = mesh.cast(slope, p(6500, 2000)).unwrap_err();
        // It crosses y = 3 m at x = 3.5 m.
        assert_eq!(hit.at.point, p(3500, 3000));
    }
}

#[test]
fn avoided_ground_does_not_stop_a_line_and_blocked_ground_does() {
    let (start, end) = (p(2 * M, 10 * M), p(18 * M, 10 * M));
    let mut mesh = field();
    let avoid = mesh
        .add_obstacle(&rect(8, 8, 12, 12), ObstacleKind::Avoid)
        .unwrap();
    let from = standing(&mesh, start);
    // Avoided ground is walked across, though a route would go round it.
    let there = mesh.cast(from, end).unwrap();
    assert_eq!(there.point, end);
    assert!(mesh.line_of_sight(from, end).is_none());
    assert!(mesh.find_path(start, end, 0).unwrap().points.len() > 2);
    // And a line that starts on it may cross it too.
    let inside = standing(&mesh, p(10 * M, 10 * M));
    assert!(mesh.cast(inside, p(19 * M, 11 * M)).is_ok());
    assert!(mesh.remove_obstacle(avoid));

    // Blocked ground stops it at the near face.
    mesh.add_obstacle(&rect(8, 8, 12, 12), ObstacleKind::Blocked)
        .unwrap();
    let from = standing(&mesh, start);
    let hit = mesh.cast(from, end).unwrap_err();
    assert_eq!(hit.at.point, p(8 * M, 10 * M));
    assert_eq!(hit.wall, (p(8 * M, 8 * M), p(8 * M, 12 * M)));
    // Avoided ground beyond blocked ground makes no difference.
    mesh.add_obstacle(&rect(14, 8, 16, 12), ObstacleKind::Avoid)
        .unwrap();
    assert_eq!(mesh.cast(from, end).unwrap_err().at.point, p(8 * M, 10 * M));
}

#[test]
fn a_line_between_two_obstacles_that_meet_is_stopped_at_the_meeting() {
    let mut mesh = field();
    mesh.add_obstacle(&rect(6, 6, 10, 10), ObstacleKind::Blocked)
        .unwrap();
    mesh.add_obstacle(&rect(10, 10, 14, 14), ObstacleKind::Blocked)
        .unwrap();
    let (north_west, south_east) = (p(8 * M, 12 * M), p(12 * M, 8 * M));
    for (from, to) in [(north_west, south_east), (south_east, north_west)] {
        let hit = mesh.cast(standing(&mesh, from), to).unwrap_err();
        assert_eq!(hit.at.point, p(10 * M, 10 * M));
        assert_ne!(hit.wall.0, hit.wall.1);
    }
    // Touching a corner is not squeezing through it.
    let (west, east) = (p(4 * M, 9 * M), p(8 * M, 11 * M));
    assert!(mesh.cast(standing(&mesh, west), east).is_ok());
}

#[test]
fn casts_agree_with_line_of_sight_and_every_hit_is_on_the_ground() {
    let (mut clear, mut stopped, mut checked) = (0, 0, 0);
    for seed in 1..=8_u64 {
        let mut world = scattered(seed, p(0, 0), false);
        for _ in 0..400 {
            let from = world.spot();
            let reach = 1 + world.rng.below(8000) as i32;
            let to = p(
                from.point.x + world.rng.below(2 * reach as usize + 1) as i32 - reach,
                from.point.y + world.rng.below(2 * reach as usize + 1) as i32 - reach,
            );
            let mesh = &world.mesh;
            let seen = mesh.line_of_sight(from, to);
            let hit = match mesh.cast(from, to) {
                // The same walk, so the same place.
                Ok(there) => {
                    assert_eq!(Some(there), seen, "{from:?} to {to:?}");
                    clear += 1;
                    continue;
                }
                Err(hit) => hit,
            };
            stopped += 1;
            assert_eq!(seen, None, "{from:?} to {to:?}");
            let at = hit.at.point;
            assert!(mesh.nearest(at, 2).is_some(), "{at:?} is off the ground");
            // On the line to a millimetre, and no further than the end.
            assert!(off_line(from.point, to, at).abs() <= 1.0, "{at:?}");
            assert!(gap(from.point, at) <= gap(from.point, to) + 1.0);
            // The ground is on the wall's left, to within the rounding.
            let (a, b) = hit.wall;
            assert_ne!(a, b);
            assert!(off_line(a, b, at) >= -2.0, "{at:?} is outside {a:?} {b:?}");
            // Where the line meets the wall at a clear angle, it is open up to
            // the stop and shut just beyond it. (At a grazing angle the
            // rounding to a millimetre can put a point back on either side.)
            let (a, b) = hit.wall;
            let (wall_x, wall_y) = (f64::from(b.x - a.x), f64::from(b.y - a.y));
            let (line_x, line_y) = (
                f64::from(to.x - from.point.x),
                f64::from(to.y - from.point.y),
            );
            let sine =
                (wall_x * line_y - wall_y * line_x).abs() / (gap(a, b) * gap(from.point, to));
            let (reached, length) = (gap(from.point, at), gap(from.point, to));
            let along = |travelled: f64| {
                p(
                    from.point.x + (line_x * travelled / length).round() as i32,
                    from.point.y + (line_y * travelled / length).round() as i32,
                )
            };
            if sine >= 0.25 && reached >= 50.0 && reached + 10.0 < length {
                assert!(
                    mesh.line_of_sight(from, along(reached - 5.0)).is_some(),
                    "{from:?} to {to:?} stopped early, at {at:?}"
                );
                assert_eq!(
                    mesh.line_of_sight(from, along(reached + 10.0)),
                    None,
                    "{from:?} to {to:?} stopped at {at:?} but sees beyond it"
                );
                checked += 1;
            }
        }
    }
    assert!(
        clear > 300 && stopped > 300 && checked > 200,
        "{clear} clear, {stopped} stopped, {checked} checked"
    );
}

#[test]
fn casts_walk_across_avoided_ground() {
    let (mut over, mut round) = (0, 0);
    for seed in 1..=8_u64 {
        let mut world = scattered(seed, p(0, 0), true);
        for _ in 0..300 {
            let from = world.spot();
            let to = p(
                from.point.x + world.rng.below(8001) as i32 - 4000,
                from.point.y + world.rng.below(8001) as i32 - 4000,
            );
            let mesh = &world.mesh;
            let cast = mesh.cast(from, to);
            // Whatever a route may walk, a unit may.
            if mesh.line_of_sight(from, to).is_some() {
                assert!(cast.is_ok(), "{from:?} to {to:?}");
            }
            match cast {
                Ok(there) => {
                    assert_eq!(there.point, to);
                    assert!(mesh.contains(there.poly, to));
                    over += 1;
                }
                Err(hit) => {
                    assert!(mesh.nearest(hit.at.point, 2).is_some());
                    round += 1;
                }
            }
        }
    }
    assert!(over > 200 && round > 200, "{over} over, {round} stopped");
}

// ----------------------------------------------------------- move_along

#[test]
fn open_ground_is_crossed_all_the_way() {
    let mesh = field();
    let from = on(PolyId(0), p(2 * M, 3 * M));
    for to in [
        p(3 * M, 3 * M),
        p(19 * M, 17 * M),
        p(0, 0),
        p(20 * M, 20 * M),
    ] {
        let there = mesh.move_along(from, to);
        assert_eq!(there, on(PolyId(0), to));
    }
    assert_eq!(mesh.move_along(from, from.point), from);
}

#[test]
fn a_move_straight_into_a_wall_stops_at_it() {
    let mesh = field();
    let from = on(PolyId(0), p(15 * M, 10 * M));
    let there = mesh.move_along(from, p(25 * M, 10 * M));
    assert_eq!(there, on(PolyId(0), p(20 * M, 10 * M)));
    // And again from there: it stays.
    assert_eq!(mesh.move_along(there, p(25 * M, 10 * M)), there);
    // Into a block in a drawn map.
    let map = Map::drawn(&["......", ".####.", "a.##.A", "......"]);
    let mesh = map.navmesh();
    let from = standing(&mesh, map.at('a'));
    let there = mesh.move_along(from, p(3 * M, 1500));
    assert_eq!(there.point, p(2 * M, 1500));
}

#[test]
fn a_move_at_an_angle_into_a_wall_slides_along_it() {
    let mesh = field();
    // Up and to the right into the wall at x = 20 m: it meets it at
    // (20 m, 12.5 m) and has 2.5 m of the 10 m of height left to climb.
    let from = on(PolyId(0), p(10 * M, 10 * M));
    let there = mesh.move_along(from, p(30 * M, 15 * M));
    assert_eq!(there, on(PolyId(0), p(20 * M, 15 * M)));
    // The same into each of the other walls.
    let to = |dx: i32, dy: i32| p(10 * M + dx, 10 * M + dy);
    assert_eq!(
        mesh.move_along(from, to(-30 * M, 6 * M)).point,
        p(0, 10 * M + 6 * M)
    );
    assert_eq!(
        mesh.move_along(from, to(8 * M, 30 * M)).point,
        p(10 * M + 8 * M, 20 * M)
    );
    assert_eq!(
        mesh.move_along(from, to(-4 * M, -30 * M)).point,
        p(10 * M - 4 * M, 0)
    );
    // Nearly along the wall: almost all of the move is kept.
    let from = on(PolyId(0), p(19 * M, 2 * M));
    let there = mesh.move_along(from, p(20 * M + 100, 12 * M));
    assert_eq!(there.point, p(20 * M, 12 * M));
}

#[test]
fn a_slide_continues_into_the_polygons_beyond() {
    // The wall of the block runs on up through the polygon above.
    let map = Map::drawn(&["........", "..###...", "a.###..A", "........"]);
    for mesh in [map.navmesh(), map.mesh_with_obstacles()] {
        let from = standing(&mesh, p(1500, 1500));
        // To the east face at (2 m, 1.8 m), then 0.3 m further up it, in the
        // next polygon.
        let there = mesh.move_along(from, p(2500, 2100));
        assert_eq!(there.point, p(2000, 2100));
        assert!(mesh.contains(there.poly, there.point));
        // And down it: the face is met at (2 m, 1.2 m), and the slide takes
        // it past the block's corner into the row below.
        let there = mesh.move_along(standing(&mesh, p(1500, 1500)), p(2500, 900));
        assert_eq!(there.point, p(2000, 900));
        assert!(mesh.contains(there.poly, there.point));
    }
}

#[test]
fn a_move_into_a_corner_stops_in_the_corner() {
    let mesh = field();
    let from = on(PolyId(0), p(15 * M, 15 * M));
    let there = mesh.move_along(from, p(25 * M, 25 * M));
    assert_eq!(there, on(PolyId(0), p(20 * M, 20 * M)));
    // Sliding along a wall into the corner it leads to.
    let from = on(PolyId(0), p(19 * M, 10 * M));
    let there = mesh.move_along(from, p(24 * M, 30 * M));
    assert_eq!(there.point, p(20 * M, 20 * M));
    // Inside the L, at its inner corner.
    let mesh = l_shape();
    let from = on(A, p(500, 500));
    let there = mesh.move_along(from, p(500, 3 * M));
    assert_eq!(there.point, p(500, M));
}

#[test]
fn a_move_slides_along_the_slanted_side_of_an_obstacle() {
    // A diamond with sides at 45 degrees, a 3 m step either way.
    let mut mesh = field();
    let diamond = [
        p(13 * M, 10 * M),
        p(10 * M, 13 * M),
        p(7 * M, 10 * M),
        p(10 * M, 7 * M),
    ];
    mesh.add_obstacle(&diamond, ObstacleKind::Blocked).unwrap();
    // Heading east from 3 m west of the face x + y = 17 m, 0.5 m below its
    // middle, and aimed 4 m past it.
    let from = standing(&mesh, p(4 * M, 9500));
    let to = p(12 * M, 9500);
    let there = mesh.move_along(from, to);
    // It meets the face at (7.5 m, 9.5 m) with 4.5 m left to go, of which
    // the part along the face (down and to the right) is 4.5 / sqrt 2 m.
    let slid = 4500.0 / 2.0_f64.sqrt();
    let want = (
        7500.0 + slid / 2.0_f64.sqrt(),
        9500.0 - slid / 2.0_f64.sqrt(),
    );
    assert!(
        (f64::from(there.point.x) - want.0).abs() <= 2.0
            && (f64::from(there.point.y) - want.1).abs() <= 2.0,
        "{:?} against {want:?}",
        there.point
    );
    assert!(mesh.nearest(there.point, 2).is_some());
    // On the face to within the rounding: x + y = 17 m.
    assert!((there.point.x + there.point.y - 17 * M).abs() <= 3);
}

#[test]
fn moves_never_leave_the_ground_nor_go_further_than_asked() {
    let mut steps = 0;
    for seed in 1..=8_u64 {
        let mut world = scattered(seed, p(0, 0), true);
        // From random places, and then in a long walk from where each step
        // ended, so that the rounding of one step meets the next.
        let mut at = world.spot();
        for step in 0..600 {
            let from = if step % 3 == 0 { world.spot() } else { at };
            let reach = 20 + world.rng.below(1500) as i32;
            let to = p(
                from.point.x + world.rng.below(2 * reach as usize + 1) as i32 - reach,
                from.point.y + world.rng.below(2 * reach as usize + 1) as i32 - reach,
            );
            let there = world.mesh.move_along(from, to);
            assert!(
                world.mesh.nearest(there.point, 2).is_some(),
                "seed {seed}: {from:?} to {to:?} ended off the ground at {there:?}"
            );
            assert!(
                gap(from.point, there.point) <= gap(from.point, to) + 2.0,
                "seed {seed}: {from:?} to {to:?} went to {there:?}"
            );
            at = there;
            steps += 1;
        }
    }
    assert_eq!(steps, 4800);
}

#[test]
fn a_unit_pressed_against_a_slanted_wall_slides_the_whole_length_of_it() {
    // A long slanted block across a mesh of 1 m rows: the face the unit is
    // pressed against crosses the edges between polygons again and again.
    let mut mesh = Map::open(12, 6).navmesh();
    let block = [p(2000, 300), p(10_000, 3000), p(10_000, 3600), p(2000, 900)];
    mesh.add_obstacle(&block, ObstacleKind::Blocked).unwrap();
    let mut unit = standing(&mesh, p(5000, 500));
    let face = (8000.0_f64, 2700.0_f64);
    let length = face.0.hypot(face.1);

    // 200 mm along x and 400 up each step: about 317 mm of it along the face.
    let mut slid = Vec::new();
    for _ in 0..12 {
        let before = unit.point;
        unit = mesh.move_along(unit, p(before.x + 200, before.y + 400));
        assert!(mesh.nearest(unit.point, 2).is_some());
        let (dx, dy) = (
            f64::from(unit.point.x - before.x),
            f64::from(unit.point.y - before.y),
        );
        slid.push((dx * face.0 + dy * face.1) / length);
    }
    // The first step walks up to the face; after that each step slides all of
    // its along-the-face part, to within the rounding.
    for (step, &along) in slid.iter().enumerate().skip(2) {
        assert!(
            (along - 317.0).abs() <= 3.0,
            "step {step} slid {along:.1}: {slid:?}"
        );
    }
    // And the unit is on the face's line, never through it: the face is the
    // line y = 300 + 0.3375 (x - 2000).
    let drift = f64::from(unit.point.y) - (300.0 + 0.3375 * f64::from(unit.point.x - 2000));
    assert!(drift.abs() < 4.0, "{drift}");
}

// ------------------------------------------------------------ walls_near

#[test]
fn there_are_no_walls_in_the_middle_of_open_ground() {
    let mesh = field();
    let middle = on(PolyId(0), p(10 * M, 10 * M));
    assert_eq!(mesh.walls_near(middle, 5 * M), []);
    assert_eq!(mesh.walls_near(middle, 10 * M - 1), []);
    assert_eq!(mesh.walls_near(middle, -1), []);
    // Exactly 10 m away is within reach, all four sides.
    assert_eq!(
        mesh.walls_near(middle, 10 * M),
        [
            (p(0, 0), p(20 * M, 0)),
            (p(20 * M, 0), p(20 * M, 20 * M)),
            (p(20 * M, 20 * M), p(0, 20 * M)),
            (p(0, 20 * M), p(0, 0)),
        ]
    );
}

#[test]
fn near_a_corner_there_are_two_walls() {
    let mesh = field();
    let corner = on(PolyId(0), p(M, M));
    assert_eq!(
        mesh.walls_near(corner, 1500),
        [(p(0, 0), p(20 * M, 0)), (p(0, 20 * M), p(0, 0))]
    );
    // Reach is measured to the nearest point of the wall, not to its ends.
    let side = on(PolyId(0), p(10 * M, M));
    assert_eq!(mesh.walls_near(side, M), [(p(0, 0), p(20 * M, 0))]);
    assert_eq!(mesh.walls_near(side, M - 1), []);
    // Only the part of the mesh edge that is wall: the L has a notch.
    let l = l_shape();
    let at = on(A, p(900, 900));
    let walls = l.walls_near(at, 500);
    assert!(walls.contains(&(p(M, M), p(0, M))), "{walls:?}");
}

#[test]
fn an_obstacle_has_walls_if_it_is_blocked_and_none_if_it_is_avoided() {
    let side = on(PolyId(0), p(6 * M, 10 * M));
    let near = |mesh: &NavMesh| {
        let mut walls = mesh.walls_near(standing(mesh, side.point), 3 * M);
        walls.sort();
        walls
    };

    let mut mesh = field();
    let id = mesh
        .add_obstacle(&rect(8, 8, 12, 12), ObstacleKind::Avoid)
        .unwrap();
    assert_eq!(near(&mesh), []);
    mesh.remove_obstacle(id);

    mesh.add_obstacle(&rect(8, 8, 12, 12), ObstacleKind::Blocked)
        .unwrap();
    // The west face, and the near parts of the south and north faces, which
    // are 2.83 m away at their west ends.
    let mut expected = vec![
        (p(8 * M, 8 * M), p(8 * M, 12 * M)),
        (p(12 * M, 8 * M), p(8 * M, 8 * M)),
        (p(8 * M, 12 * M), p(12 * M, 12 * M)),
    ];
    expected.sort();
    assert_eq!(near(&mesh), expected);
    // The east face is within 6 m as the crow flies, but behind the obstacle:
    // over the ground it is further off, and is not listed.
    let walls = mesh.walls_near(standing(&mesh, side.point), 6 * M);
    assert!(!walls.contains(&(p(12 * M, 12 * M), p(12 * M, 8 * M))));
    // Once the way round to it is within reach, it is.
    let walls = mesh.walls_near(standing(&mesh, side.point), 7 * M);
    assert!(walls.contains(&(p(12 * M, 12 * M), p(12 * M, 8 * M))));
    // Avoided ground over the unit and the west face: the face is now the
    // edge of two pieces, one of them cut at y = 9 m by the avoided ground,
    // so it is listed in two stretches. Nothing else changes.
    mesh.add_obstacle(&rect(4, 9, 7, 11), ObstacleKind::Avoid)
        .unwrap();
    let mut with_avoid = vec![
        (p(8 * M, 8 * M), p(8 * M, 9 * M)),
        (p(8 * M, 9 * M), p(8 * M, 12 * M)),
        (p(12 * M, 8 * M), p(8 * M, 8 * M)),
        (p(8 * M, 12 * M), p(12 * M, 12 * M)),
    ];
    with_avoid.sort();
    assert_eq!(near(&mesh), with_avoid);
}

#[test]
fn walls_near_lists_every_wall_within_reach_and_the_same_list_twice() {
    let mut listed = 0;
    for seed in 1..=6_u64 {
        let mut world = scattered(seed, p(0, 0), true);
        for _ in 0..200 {
            let at = world.spot();
            let reach = 500 + world.rng.below(6000) as i32;
            let walls = world.mesh.walls_near(at, reach);
            assert_eq!(walls, world.mesh.walls_near(at, reach));
            for &(a, b) in &walls {
                assert_ne!(a, b);
                // Within reach of the point, to the rounding of the nearest point.
                let (ax, ay, bx, by) = (
                    f64::from(a.x),
                    f64::from(a.y),
                    f64::from(b.x),
                    f64::from(b.y),
                );
                let (px, py) = (f64::from(at.point.x), f64::from(at.point.y));
                let length = (bx - ax).hypot(by - ay);
                let along = (((px - ax) * (bx - ax) + (py - ay) * (by - ay)) / (length * length))
                    .clamp(0.0, 1.0);
                let near = (px - (ax + along * (bx - ax))).hypot(py - (ay + along * (by - ay)));
                assert!(
                    near <= f64::from(reach) + 0.01,
                    "{a:?} {b:?} is {near} away"
                );
                // The ground is on the left of a wall, or on it.
                assert!(
                    mesh_side(&world.mesh, a, b),
                    "seed {seed}: no ground left of {a:?} {b:?}"
                );
            }
            listed += walls.len();
        }
    }
    assert!(listed > 1000, "{listed} walls");
}

/// Whether there is ground just left of the middle of the wall `a`-`b`.
fn mesh_side(mesh: &NavMesh, a: Point, b: Point) -> bool {
    let middle = p((a.x + b.x) / 2, (a.y + b.y) / 2);
    // 5 mm to the left of the wall.
    let (dx, dy) = (f64::from(b.x - a.x), f64::from(b.y - a.y));
    let length = dx.hypot(dy);
    let left = p(
        middle.x + (-dy / length * 5.0).round() as i32,
        middle.y + (dx / length * 5.0).round() as i32,
    );
    mesh.nearest(left, 2).is_some()
}

// ----------------------------------------------------------------- mover

fn limits(top: u32, accel: u32, brake: u32, turn: Angle) -> Kinematics {
    Kinematics {
        radius: 500,
        top_speed: top,
        accel,
        brake,
        turn,
        turning: Turning::Slowing,
    }
}

#[test]
fn a_mover_accelerates_to_top_speed_and_brakes_to_a_stop() {
    let mesh = field();
    let k = limits(100_000, 10_000, 20_000, Angle::HALF);
    let mut mover = Mover::new(standing(&mesh, p(2 * M, 10 * M)), Angle::ZERO);
    let far = Velocity { x: 1_000_000, y: 0 };

    // 10, 20, ... 100 mm a tick, and then 100 mm a tick.
    let mut x = 2_000_000_i64;
    for tick in 1..=14_i64 {
        let moved = mover.step(&mesh, &k, far);
        let speed = (10_000 * tick).min(100_000);
        assert_eq!(mover.speed, speed as u32, "tick {tick}");
        assert_eq!(
            moved,
            Velocity {
                x: speed as i32,
                y: 0
            }
        );
        x += speed;
        assert_eq!(mover.exact(), (x, 10_000_000), "tick {tick}");
    }
    assert_eq!(mover.heading, Angle::ZERO);

    // Told to stop, it loses 20 mm a tick: 80, 60, 40, 20, 0.
    for speed in [80_000, 60_000, 40_000, 20_000, 0] {
        let moved = mover.step(&mesh, &k, Velocity::ZERO);
        assert_eq!(mover.speed, speed);
        assert_eq!(moved.x, speed as i32);
        x += i64::from(speed);
    }
    assert_eq!(mover.exact(), (x, 10_000_000));
    // 550 mm to get up to speed, 400 at speed and 200 braking.
    assert_eq!(mover.at.point, p(2 * M + 550 + 400 + 200, 10 * M));
    // Still: nothing moves, and the heading stays.
    assert_eq!(mover.step(&mesh, &k, Velocity::ZERO), Velocity::ZERO);
    assert_eq!(mover.heading, Angle::ZERO);
}

#[test]
fn a_mover_turns_by_no_more_than_its_limit_and_slows_while_it_turns() {
    let mesh = field();
    // A quarter of a quarter turn a tick, and an acceleration that takes
    // it straight to the speed it can have.
    let k = limits(100_000, u32::MAX, u32::MAX, Angle(1 << 28));
    let mut mover = Mover::new(standing(&mesh, p(10 * M, 10 * M)), Angle::ZERO);
    let up = Velocity { x: 0, y: 100_000 };

    // 67.5, 45, 22.5 and then 0 degrees of turn are left after each tick.
    for (tick, left) in [(1, 67.5_f64), (2, 45.0), (3, 22.5), (4, 0.0), (5, 0.0)] {
        mover.step(&mesh, &k, up);
        let turned = 22.5 * f64::from(tick.min(4));
        assert!(
            (radians(mover.heading).to_degrees() - turned).abs() < 1e-3,
            "tick {tick}"
        );
        let allowed = 100_000.0 * left.to_radians().cos();
        assert!(
            (f64::from(mover.speed) - allowed).abs() <= 1.0,
            "tick {tick}: speed {} against {allowed}",
            mover.speed
        );
    }
    assert_eq!(mover.heading, Angle::QUARTER);
    assert_eq!(mover.speed, 100_000);

    // Told to go the way it came, it turns clockwise at the same rate. It
    // does not move at all while the turn left is a quarter or more: 157.5,
    // 135, 112.5 and 90 degrees. With 67.5 left it moves again.
    let mut mover = Mover::new(standing(&mesh, p(10 * M, 10 * M)), Angle::ZERO);
    let back = Velocity { x: -100_000, y: 0 };
    let start = mover.at.point;
    for tick in 1..=4 {
        mover.step(&mesh, &k, back);
        assert_eq!(mover.heading, -Angle(tick << 28));
        assert_eq!(mover.speed, 0);
        assert_eq!(mover.at.point, start);
    }
    mover.step(&mesh, &k, back);
    assert_eq!(mover.heading, -Angle(5 << 28));
    assert!(
        mover.speed > 38_000 && mover.speed < 38_500,
        "{}",
        mover.speed
    );
}

#[test]
fn a_mover_keeps_the_part_of_a_millimetre_it_cannot_show() {
    let mesh = field();
    let k = limits(300, 300, 300, Angle::HALF);
    let start = p(5 * M, 5 * M);
    let mut mover = Mover::new(standing(&mesh, start), Angle::ZERO);
    let slow = Velocity { x: 300, y: 0 };
    for tick in 1..=10_i64 {
        mover.step(&mesh, &k, slow);
        // 0.3 mm a tick: the true position is exact, the millimetre follows it.
        assert_eq!(mover.exact(), (5_000_000 + 300 * tick, 5_000_000));
        assert_eq!(
            i64::from(mover.at.point.x),
            (5_000_000 + 300 * tick + 500).div_euclid(1000)
        );
    }
    // 10 ticks of 0.3 mm is exactly 3 mm.
    assert_eq!(mover.at.point, p(5 * M + 3, 5 * M));
    assert_eq!(mover.exact(), (5_003_000, 5_000_000));

    // The same, going backwards and on both axes.
    let mut mover = Mover::new(standing(&mesh, start), Angle::ZERO);
    let diagonal = Velocity { x: -300, y: 400 };
    for _ in 0..10 {
        mover.step(&mesh, &limits(500, 500, 500, Angle::HALF), diagonal);
    }
    let (x, y) = mover.exact();
    // The speed is 500 and the direction is the table's, so within a part
    // in a million of 3 mm back and 4 mm up.
    assert!(
        (x - 4_997_000).abs() <= 10 && (y - 5_004_000).abs() <= 10,
        "{x} {y}"
    );
}

#[test]
fn a_wall_stops_a_mover_and_it_slides() {
    let mesh = field();
    // Facing north-east, wanting to go that way at 141 mm a tick.
    let k = limits(141_421, u32::MAX, u32::MAX, Angle::HALF);
    let mut mover = Mover::new(standing(&mesh, p(19_950, 5 * M)), Angle(1 << 29));
    let want = Velocity {
        x: 100_000,
        y: 100_000,
    };
    let mut ys = Vec::new();
    for _ in 0..4 {
        mover.step(&mesh, &k, want);
        // Never past the wall, and on it from the first tick.
        assert_eq!(mover.at.point.x, 20 * M);
        ys.push(mover.at.point.y);
        // Nothing is kept of the part across the wall.
        assert_eq!(mover.exact().0 % 1000, 0);
    }
    // The first step is 100 mm up and 100 mm right, with 50 mm of that
    // taken by the wall; all 100 of the upward part is kept, and each step
    // after that slides 100 mm up.
    assert_eq!(ys[0], 5 * M + 100);
    assert!(
        ys.windows(2)
            .all(|pair| (pair[1] - pair[0] - 100).abs() <= 1),
        "{ys:?}"
    );
}

#[test]
fn a_mover_meeting_a_wall_nearly_head_on_creeps_along_it() {
    let mesh = field();
    // 100 mm a tick, wanting to go 0.3 mm up for each of them: a hundredth
    // of a degree off square on to the wall at x = 20 m.
    let k = limits(100_000, u32::MAX, u32::MAX, Angle::HALF);
    let mut mover = Mover::new(standing(&mesh, p(20 * M, 5 * M)), Angle::ZERO);
    let want = Velocity { x: 100_000, y: 300 };
    let before = mover.exact();
    for tick in 1..=100 {
        mover.step(&mesh, &k, want);
        assert_eq!(mover.at.point.x, 20 * M);
        // The creep adds up to a whole millimetre every third tick or so,
        // though it is 0.3 mm a tick: it is not rounded away.
        let (_, y) = mover.exact();
        let expected = before.1 + 300 * tick;
        assert!(
            (y - expected).abs() <= 1000,
            "tick {tick}: {y} um, not {expected} um"
        );
    }
    assert_eq!(mover.at.point.y, 5 * M + 30);
}

#[test]
fn a_mover_off_the_ground_stays_put() {
    let mesh = field();
    let k = limits(100_000, 10_000, 10_000, Angle::HALF);
    let off = on(PolyId(0), p(30 * M, 30 * M));
    let mut mover = Mover::new(off, Angle::ZERO);
    mover.velocity = Velocity { x: 5, y: 5 };
    let moved = mover.step(&mesh, &k, Velocity { x: 100_000, y: 0 });
    assert_eq!(moved, Velocity::ZERO);
    assert_eq!(mover.velocity, Velocity::ZERO);
    assert_eq!(mover.at, off);
    assert_eq!(mover.speed, 0);
}

#[test]
fn placing_a_mover_drops_its_remainder_and_keeps_its_speed() {
    let mesh = field();
    let k = limits(100_000, 100_000, 10_000, Angle::HALF);
    let mut mover = Mover::new(standing(&mesh, p(5 * M, 5 * M)), Angle::QUARTER);
    mover.step(&mesh, &k, Velocity { x: 0, y: 70_700 });
    assert_eq!(mover.exact(), (5_000_000, 5_070_700));
    mover.place(standing(&mesh, p(8 * M, 9 * M)));
    assert_eq!(mover.exact(), (8_000_000, 9_000_000));
    assert_eq!((mover.speed, mover.heading), (70_700, Angle::QUARTER));
}

#[test]
fn walls_near_into_fills_the_list_it_is_given_with_what_walls_near_gives() {
    let mut out = vec![(p(1, 2), p(3, 4)); 3];
    for seed in 1..=4_u64 {
        let mut world = scattered(seed, p(0, 0), true);
        for _ in 0..100 {
            let at = world.spot();
            let reach = 500 + world.rng.below(6000) as i32;
            // Whatever the list held, it holds what `walls_near` returns.
            world.mesh.walls_near_into(at, reach, &mut out);
            assert_eq!(out, world.mesh.walls_near(at, reach));
        }
    }
}

#[test]
fn a_push_moves_a_mover_and_leaves_its_heading_speed_and_velocity() {
    let mesh = field();
    let k = limits(100_000, 100_000, 10_000, Angle::HALF);
    let mut mover = Mover::new(standing(&mesh, p(5 * M, 5 * M)), Angle::QUARTER);
    mover.step(&mesh, &k, Velocity { x: 0, y: 70_700 });
    let before = (mover.heading, mover.speed, mover.velocity);
    mover.push(&mesh, (300_400, -200_700));
    assert_eq!(mover.exact(), (5_300_400, 4_870_000));
    assert_eq!((mover.heading, mover.speed, mover.velocity), before);
    // Pushes below a millimetre are kept and add up, as steps do.
    for _ in 0..10 {
        mover.push(&mesh, (400, 0));
    }
    assert_eq!(mover.exact(), (5_304_400, 4_870_000));
    // A step goes on from where the push left it.
    mover.step(&mesh, &k, Velocity { x: 0, y: 70_700 });
    assert_eq!(mover.exact(), (5_304_400, 4_940_700));
}

#[test]
fn a_push_stops_at_a_wall_and_does_nothing_off_the_ground() {
    let mesh = field();
    // The field's edge is at x = 0: a push toward it stops there.
    let mut mover = Mover::new(standing(&mesh, p(M, 5 * M)), Angle::ZERO);
    mover.push(&mesh, (-5_000_000, 0));
    assert_eq!(mover.at.point.x, 0);
    // And off the ground nothing moves it.
    let off = on(PolyId(0), p(30 * M, 30 * M));
    let mut away = Mover::new(off, Angle::ZERO);
    away.push(&mesh, (1_000_000, 1_000_000));
    assert_eq!(away.at, off);
}

// ------------------------------------------- obstacles that meet at a point
//
// Two blocked obstacles that meet at a point close the way between them:
// `line_of_sight` does not pass, and nor may a move. A unit on the point is
// on one side of the two, and a move that comes to it from the other side
// must end beside it, on its own ground, not on it and not past it.

/// The corners of an axis-aligned rectangle, counter-clockwise, in
/// millimetres. (`rect` takes metres.)
fn block(x0: i32, y0: i32, x1: i32, y1: i32) -> [Point; 4] {
    [p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)]
}

/// The point where the obstacles of the hand-made maps meet.
const PINCH: Point = Point::new(10 * M, 10 * M);

/// One of the four quarters of the ground round [`PINCH`]: `x` is 1 for the
/// east side and -1 for the west, `y` is 1 for the north and -1 for the south.
#[derive(Clone, Copy, Debug)]
struct Quarter {
    x: i32,
    y: i32,
}

impl Quarter {
    /// The point `east` mm east of the meeting point and `north` mm north of
    /// it, turned into this quarter: the same distances, but on its side.
    fn at(self, east: i32, north: i32) -> Point {
        p(PINCH.x + self.x * east, PINCH.y + self.y * north)
    }

    /// The point on the far side of the meeting point: the same distances
    /// the other way.
    fn across(self, east: i32, north: i32) -> Point {
        p(PINCH.x - self.x * east, PINCH.y - self.y * north)
    }

    /// Whether `q` is in this quarter, its edges included.
    fn holds(self, q: Point) -> bool {
        self.x * (q.x - PINCH.x) >= 0 && self.y * (q.y - PINCH.y) >= 0
    }
}

/// A field of 20 m with two blocked rectangles that meet at [`PINCH`], and
/// the two quarters of free ground there.
///
/// Rectangles to the north-west and the south-east leave the north-east and
/// the south-west free. `mirrored` puts them on the other diagonal, and
/// `reversed` lays them in the other order, which changes which quarter the
/// point reads as.
fn pinched_field(mirrored: bool, reversed: bool) -> (NavMesh, [Quarter; 2]) {
    let (first, second, quarters) = if mirrored {
        (
            block(7000, 7000, 10_000, 10_000),
            block(10_000, 10_000, 13_000, 13_000),
            [Quarter { x: -1, y: 1 }, Quarter { x: 1, y: -1 }],
        )
    } else {
        (
            block(7000, 10_000, 10_000, 13_000),
            block(10_000, 7000, 13_000, 10_000),
            [Quarter { x: 1, y: 1 }, Quarter { x: -1, y: -1 }],
        )
    };
    let mut mesh = field();
    let laid = if reversed {
        [second, first]
    } else {
        [first, second]
    };
    for shape in laid {
        mesh.add_obstacle(&shape, ObstacleKind::Blocked).unwrap();
    }
    (mesh, quarters)
}

/// The four hand-made maps, each with a name for failure messages.
fn pinched_fields() -> Vec<(String, NavMesh, [Quarter; 2])> {
    let mut maps = Vec::new();
    for mirrored in [false, true] {
        for reversed in [false, true] {
            let (mesh, quarters) = pinched_field(mirrored, reversed);
            let name = format!(
                "{} diagonal, laid {}",
                if mirrored { "falling" } else { "rising" },
                if reversed { "second first" } else { "in order" }
            );
            maps.push((name, mesh, quarters));
        }
    }
    maps
}

/// Checks the end of a move that was aimed through or at [`PINCH`] by a unit
/// that began on the ground `own` describes: it is not on the far side, it is
/// within 2 mm of the point, and it reads as its own side, which is to say
/// that the next move reads it as the place it came from. `from` is anywhere
/// on the unit's own ground that sees `end`.
fn check_beside_the_point(
    mesh: &NavMesh,
    own: impl Fn(Point) -> bool,
    from: Point,
    end: Location,
    what: &str,
) {
    assert!(
        own(end.point),
        "{what}: ended on the far side, at {:?}",
        end.point
    );
    assert!(
        dist_sq(end.point, PINCH) <= 4,
        "{what}: ended at {:?}, more than 2 mm from the meeting point",
        end.point
    );
    assert!(
        mesh.line_of_sight(end, from).is_some(),
        "{what}: ended at {end:?}, which reads as the far side: it sees nothing of {from:?}"
    );
}

/// Starts in a quarter, as east and north of the meeting point: on the
/// diagonal, off it, and along each of the walls into it.
const STARTS: [(i32, i32); 6] = [
    (1000, 1000),
    (2000, 2500),
    (3000, 1000),
    (1000, 3000),
    (2000, 0),
    (0, 2000),
];

#[test]
fn a_move_through_the_meeting_point_of_two_obstacles_ends_beside_it_on_its_own_side() {
    // The fault this guards against: from the side the point does not read
    // as, a move ended on the far side, or on the point, which reads as the
    // far side.
    for (name, mesh, quarters) in pinched_fields() {
        for own in quarters {
            for (east, north) in STARTS {
                for stretch in [1, 2] {
                    let start = standing(&mesh, own.at(east, north));
                    let to = own.across(east * stretch, north * stretch);
                    // The sight check refuses the way, and rightly.
                    assert_eq!(mesh.line_of_sight(start, to), None, "{name}");
                    let what = format!("{name}: {:?} toward {to:?}", start.point);
                    let mut end = mesh.move_along(start, to);
                    check_beside_the_point(&mesh, |q| own.holds(q), start.point, end, &what);
                    // And on from there, toward the far side again.
                    for _ in 0..3 {
                        end = mesh.move_along(end, to);
                        check_beside_the_point(&mesh, |q| own.holds(q), start.point, end, &what);
                    }
                }
            }
        }
    }
}

#[test]
fn a_move_to_the_meeting_point_of_two_obstacles_ends_on_it_from_one_side_only() {
    // The fault: a move to the point ended on it from both sides, and from
    // one of them the point reads as the far side.
    for (name, mesh, quarters) in pinched_fields() {
        let mut on_the_point = Vec::new();
        for own in quarters {
            let mut count = 0;
            for (east, north) in STARTS {
                let start = standing(&mesh, own.at(east, north));
                let what = format!("{name}: {:?} toward the point", start.point);
                let end = mesh.move_along(start, PINCH);
                check_beside_the_point(&mesh, |q| own.holds(q), start.point, end, &what);
                count += usize::from(end.point == PINCH);
                // The next move, away to the far side, and the one after,
                // back at the point.
                let away = mesh.move_along(end, own.across(east, north));
                check_beside_the_point(&mesh, |q| own.holds(q), start.point, away, &what);
                let back = mesh.move_along(away, PINCH);
                check_beside_the_point(&mesh, |q| own.holds(q), start.point, back, &what);
            }
            on_the_point.push(count);
        }
        // The point reads as one of the two quarters. A move from that one
        // ends on the point, as before; a move from the other ends beside it.
        on_the_point.sort_unstable();
        assert_eq!(
            on_the_point,
            [0, STARTS.len()],
            "{name}: starts that ended on the point, from each quarter"
        );
    }
}

/// The starts and aims of slides along a wall into the meeting point, and
/// whether the wall runs north and south. A unit starts 200 mm out from the
/// wall and 2 m along it from the point, and is aimed at a place 600 mm in
/// from the wall on the far side and 2 m past the point. It meets the wall a
/// quarter of the way, 1 m from the point, and the rest of the move takes it
/// along the wall to the point.
fn slides(own: Quarter) -> [(Point, Point, bool); 2] {
    [
        // Along the wall that runs north and south through the point.
        (own.at(200, 2000), own.across(600, 2000), true),
        // And along the one that runs east and west.
        (own.at(2000, 200), own.across(2000, 600), false),
    ]
}

#[test]
fn a_slide_along_a_wall_into_the_meeting_point_stays_on_its_own_side() {
    // The fault: from one quarter the slide ended on the point, which reads
    // as the far side, and the next move went on along the far wall.
    for (name, mesh, quarters) in pinched_fields() {
        for own in quarters {
            for (from, to, vertical) in slides(own) {
                let start = standing(&mesh, from);
                // It does meet the wall, on the wall's own line.
                let hit = mesh.cast(start, to).unwrap_err().at.point;
                let on_the_wall = if vertical { hit.x } else { hit.y };
                let wall_at = if vertical { PINCH.x } else { PINCH.y };
                assert_eq!(on_the_wall, wall_at, "{name}: {from:?} toward {to:?}");
                assert!(
                    own.holds(hit) && dist_sq(hit, PINCH) >= 1_000_000,
                    "{hit:?}"
                );

                let what = format!("{name}: {from:?} toward {to:?}");
                let mut end = mesh.move_along(start, to);
                check_beside_the_point(&mesh, |q| own.holds(q), from, end, &what);
                for _ in 0..3 {
                    end = mesh.move_along(end, to);
                    check_beside_the_point(&mesh, |q| own.holds(q), from, end, &what);
                }
            }
        }
    }
}

/// How many ticks a mover is driven at the meeting point for.
const TICKS: usize = 300;

/// Drives a unit from `own`'s quarter at the far side of the point, from
/// off the diagonal so that it meets a wall first, and checks every tick
/// that it is still on its own side. `go` makes one tick of it and takes
/// the mover, the mesh and the way to go.
fn drive_at_the_point(
    mesh: &NavMesh,
    own: Quarter,
    what: &str,
    mut go: impl FnMut(&mut Mover, &NavMesh, Point, Point),
) {
    let (from, to) = (own.at(2000, 2500), own.across(3000, 3500));
    let heading = Angle::of(i64::from(to.x - from.x), i64::from(to.y - from.y)).unwrap();
    let mut mover = Mover::new(standing(mesh, from), heading);
    for tick in 1..=TICKS {
        go(&mut mover, mesh, from, to);
        let at = mover.at;
        assert!(
            own.holds(at.point),
            "{what}: crossed at tick {tick}, to {:?}",
            at.point
        );
        assert!(
            mesh.line_of_sight(at, from).is_some(),
            "{what}: at tick {tick} it is at {at:?}, which reads as the far side"
        );
    }
    assert!(
        dist_sq(mover.at.point, PINCH) <= 4,
        "{what}: ended at {:?}, not at the meeting point",
        mover.at.point
    );
}

#[test]
fn a_mover_driven_at_the_meeting_point_of_two_obstacles_never_crosses() {
    // The fault: from one quarter it stopped on the point, which reads as
    // the far side, and the next tick took it across.
    let limits = typical_limits();
    for (name, mesh, quarters) in pinched_fields() {
        for own in quarters {
            drive_at_the_point(&mesh, own, &name, |mover, mesh, from, to| {
                let heading =
                    Angle::of(i64::from(to.x - from.x), i64::from(to.y - from.y)).unwrap();
                mover.step(mesh, &limits, Velocity::of(heading, limits.top_speed));
            });
        }
    }
}

#[test]
fn a_mover_pushed_at_the_meeting_point_of_two_obstacles_never_crosses() {
    // The fault is the same as for the driven one.
    for (name, mesh, quarters) in pinched_fields() {
        for own in quarters {
            drive_at_the_point(&mesh, own, &name, |mover, mesh, from, to| {
                // 300 mm and 350 mm a tick, in micrometres.
                let by = (
                    i64::from(to.x - from.x) * 100,
                    i64::from(to.y - from.y) * 100,
                );
                mover.push(mesh, by);
            });
        }
    }
}

/// How far a unit walks to get from `from` to `to` by the route the mesh
/// plans, in millimetres, or `None` where there is no route.
fn by_route(mesh: &NavMesh, from: Location, to: Location) -> Option<f64> {
    let path = mesh.find_path_between(from, to)?;
    Some(path.points.windows(2).map(|leg| gap(leg[0], leg[1])).sum())
}

/// Checks a move that began at `from` and was aimed at `to`, and ended at
/// `end`: the unit is on the ground, and the way from where it began to where
/// it ended, by the route, is no longer than the move was aimed to be, give
/// or take the rounding. A unit that has slipped between two obstacles that
/// meet at a point has no route to where it is, or one that goes round them.
/// Says what is wrong if something is.
fn walked(mesh: &NavMesh, from: Location, to: Point, end: Location) -> Result<(), String> {
    let begun = from.point;
    if mesh.nearest(end.point, 2).is_none() {
        return Err(format!(
            "{begun:?} toward {to:?} ended off the ground, at {end:?}"
        ));
    }
    let aimed = gap(begun, to);
    match by_route(mesh, from, end) {
        Some(route) if route <= aimed + 6.0 => Ok(()),
        Some(route) => Err(format!(
            "{begun:?} toward {to:?} ended at {end:?}, {route:.0} mm away by route, \
             for a move of {aimed:.0} mm"
        )),
        None => Err(format!(
            "{begun:?} toward {to:?} ended at {end:?}, which has no route from where it began"
        )),
    }
}

/// [`walked`], failing the test with `what` if it finds something wrong.
fn check_walked(mesh: &NavMesh, from: Location, to: Point, end: Location, what: &str) {
    if let Err(wrong) = walked(mesh, from, to, end) {
        panic!("{what}: {wrong}");
    }
}

/// The reflection of `q` in the meeting point.
fn across_the_point(q: Point) -> Point {
    p(2 * PINCH.x - q.x, 2 * PINCH.y - q.y)
}

/// A random point within `reach` mm of `q`, on each axis.
fn near(rng: &mut Rng, q: Point, reach: i32) -> Point {
    let mut offset = || rng.below(2 * reach as usize + 1) as i32 - reach;
    let (dx, dy) = (offset(), offset());
    p(q.x + dx, q.y + dy)
}

#[test]
fn obstacles_at_an_angle_that_meet_at_a_point_are_not_passed() {
    // Pairs of convex shapes, counter-clockwise, with a corner each at the
    // meeting point, and the slopes of the walls there: none is square to
    // the grid, so that the place where a unit is stopped must be rounded.
    let pairs: [([Point; 3], [Point; 3]); 3] = [
        // Two wedges that point at each other, level.
        (
            [p(10_000, 10_000), p(4000, 12_001), p(4000, 7999)],
            [p(10_000, 10_000), p(16_000, 7999), p(16_000, 12_001)],
        ),
        // Two others, not alike: their walls slope a seventh and a fifth,
        // and a third and two fifths.
        (
            [p(10_000, 10_000), p(3000, 10_999), p(3000, 8501)],
            [p(10_000, 10_000), p(15_000, 8003), p(15_000, 12_997)],
        ),
        // Two that point at each other on the diagonal, with walls at a half
        // and at two.
        (
            [p(10_000, 10_000), p(4001, 7003), p(7003, 4001)],
            [p(10_000, 10_000), p(15_999, 12_997), p(12_997, 15_999)],
        ),
    ];
    let (mut moves, mut at_the_point) = (0, 0);
    for (n, (first, second)) in pairs.iter().enumerate() {
        for reversed in [false, true] {
            let mut mesh = field();
            let order = if reversed {
                [second, first]
            } else {
                [first, second]
            };
            for shape in order {
                mesh.add_obstacle(shape, ObstacleKind::Blocked).unwrap();
            }
            let name = format!("pair {n}, reversed {reversed}");
            let mut rng = Rng(0x5eed_0000 + 2 * n as u64 + u64::from(reversed));
            for _ in 0..250 {
                let Some(start) = mesh.nearest(near(&mut rng, PINCH, 3500), 0) else {
                    continue;
                };
                if start.point == PINCH {
                    continue;
                }
                // Across the point, exactly or a few millimetres off it, or
                // anywhere near it.
                let first_aim = match rng.below(4) {
                    0 | 1 => across_the_point(start.point),
                    2 => near(&mut rng, across_the_point(start.point), 3),
                    _ => near(&mut rng, PINCH, 3500),
                };
                let mut at = start;
                for step in 0..4 {
                    let aim = match (step, rng.below(3)) {
                        (0, _) | (_, 0) => first_aim,
                        (_, 1) => across_the_point(at.point),
                        _ => near(&mut rng, at.point, 1500),
                    };
                    let end = mesh.move_along(at, aim);
                    check_walked(&mesh, at, aim, end, &name);
                    moves += 1;
                    at_the_point += usize::from(dist_sq(end.point, PINCH) <= 4);
                    at = end;
                }
            }
        }
    }
    // The sweep does come to the point, so that it can show a pass.
    assert!(
        at_the_point > 1000,
        "{at_the_point} of {moves} moves came to the point"
    );
}

/// Ground where the meeting point of two obstacles is in the middle of an
/// edge of the piece a unit is on, not at a corner of it.
///
/// Three obstacles are laid on the field in this order. The first, a block
/// to the east, has its first edge on y = 10 m, so it peels the whole upper
/// half of the field off as a piece of its own; the ground below is then cut
/// into pieces, and the one that holds the point, `x` from 0 to 16 m and `y`
/// up to 10 m, has it in the middle of its top edge. The second, a block
/// above the point to the west, and the third, a triangle above it to the
/// east, meet at the point. Between them, above the point, is a wedge of
/// ground, a piece that comes before the lower one in the mesh, so the point
/// reads as the wedge.
fn pinched_in_an_edge() -> NavMesh {
    let mut mesh = field();
    let east_block = [
        p(19_000, 10_000),
        p(16_000, 10_000),
        p(16_000, 7000),
        p(19_000, 7000),
    ];
    let triangle = [p(10_000, 10_000), p(14_000, 10_000), p(14_000, 13_000)];
    mesh.add_obstacle(&east_block, ObstacleKind::Blocked)
        .unwrap();
    mesh.add_obstacle(&rect(4, 10, 10, 13), ObstacleKind::Blocked)
        .unwrap();
    mesh.add_obstacle(&triangle, ObstacleKind::Blocked).unwrap();
    mesh
}

#[test]
fn a_meeting_point_in_the_middle_of_an_edge_of_the_ground_is_not_passed() {
    // The fault: the point reads as the wedge above it, so a unit that came
    // up to it from the ground below ended on it, and the next move took it
    // up into the wedge between the two obstacles.
    let mesh = pinched_in_an_edge();
    let point = standing(&mesh, PINCH);
    // The point reads as the wedge: a sight check from it sees up into the
    // wedge, and sees nothing of the ground below.
    assert!(mesh.line_of_sight(point, p(10_500, 11_500)).is_some());
    assert_eq!(mesh.line_of_sight(point, p(9500, 9000)), None);

    // The unit below the point: on the ground under y = 10 m.
    let below = |q: Point| q.y <= PINCH.y;
    let at_it = [
        // Aimed at the point, from below it, from the side and from afar.
        (p(10_000, 8000), PINCH),
        (p(9000, 9000), PINCH),
        (p(12_000, 9000), PINCH),
        // Slides along the wall, y = 10 m, into it from either side.
        (p(9000, 9500), p(10_000, 10_500)),
        (p(11_000, 9500), p(10_000, 10_500)),
    ];
    // Aimed through the point to the wedge, a unit meets the wall at the
    // point and the rest of its move may take it on along the wall, which
    // is ground: it does not go up into the wedge, and may be 2 mm from the
    // point or further.
    let through_it = [
        (p(9000, 9000), p(11_000, 11_000)),
        (p(10_000, 8000), p(10_000, 12_000)),
        (p(9500, 9000), p(10_500, 11_000)),
    ];
    let up_into_the_wedge = [p(10_500, 11_500), p(10_000, 11_000)];
    for (from, to) in at_it.into_iter().chain(through_it) {
        let start = standing(&mesh, from);
        let what = format!("below, {from:?} toward {to:?}");
        let end = mesh.move_along(start, to);
        if through_it.contains(&(from, to)) {
            assert!(below(end.point), "{what}: ended in the wedge, at {end:?}");
            assert!(
                mesh.line_of_sight(end, from).is_some(),
                "{what}: ended at {end:?}, which reads as the wedge"
            );
        } else {
            check_beside_the_point(&mesh, below, from, end, &what);
        }
        // The next move, up into the wedge, goes nowhere: it may slide along
        // the wall, but it does not enter the wedge.
        for up in up_into_the_wedge {
            let next = mesh.move_along(end, up);
            assert!(below(next.point), "{what}: then {up:?} went to {next:?}");
            assert!(
                mesh.line_of_sight(next, from).is_some(),
                "{what}: then {up:?} went to {next:?}, which reads as the wedge"
            );
        }
    }

    // The wall itself is not shut: a move along it, past the point, gets
    // through, in either direction.
    for (from, to) in [
        (p(9000, 10_000), p(11_000, 10_000)),
        (p(11_000, 10_000), p(9000, 10_000)),
    ] {
        let start = standing(&mesh, from);
        let end = mesh.move_along(start, to);
        assert_eq!(end.point, to, "along the wall from {from:?}");
        assert!(mesh.line_of_sight(end, from).is_some());
    }

    // The unit in the wedge: it comes to the point, and stays above y = 10 m.
    let wedge = |q: Point| q.y >= PINCH.y && q.x >= PINCH.x;
    let from_above = [
        (p(10_300, 11_500), PINCH),
        (p(10_300, 11_500), p(9700, 8500)),
        (p(12_000, 12_000), p(8000, 8000)),
        // Down the slanted wall of the triangle into the point and on.
        (p(10_500, 12_000), p(9800, 8000)),
    ];
    for (from, to) in from_above {
        let start = standing(&mesh, from);
        let what = format!("wedge, {from:?} toward {to:?}");
        let end = mesh.move_along(start, to);
        check_beside_the_point(&mesh, wedge, from, end, &what);
        for down in [p(9500, 9000), p(10_000, 8000)] {
            let next = mesh.move_along(end, down);
            check_beside_the_point(&mesh, wedge, from, next, &what);
        }
    }
}

/// A square grid of blocks laid over the 20 m of ground: each cell is
/// blocked or free.
struct Blocks {
    /// The side of a cell, in millimetres.
    size: i32,
    /// The number of cells along a side.
    cells: usize,
    /// Row by row, from the south.
    blocked: Vec<bool>,
    /// The line, `x` or `y`, in millimetres, where the polygons of the mesh
    /// under the grid meet, if there is one: a corner on it is between
    /// polygons, not inside one.
    seam: Option<i32>,
}

impl Blocks {
    /// A grid of `size` mm cells with `percent` in a hundred of them blocked,
    /// over a mesh whose polygons meet on `seam`.
    fn random(rng: &mut Rng, size: i32, percent: usize, seam: Option<i32>) -> Self {
        let cells = (20 * M / size) as usize;
        let blocked = (0..cells * cells)
            .map(|_| rng.below(100) < percent)
            .collect();
        Self {
            size,
            cells,
            blocked,
            seam,
        }
    }

    fn is_blocked(&self, x: usize, y: usize) -> bool {
        self.blocked[y * self.cells + x]
    }

    /// Lays an obstacle over each blocked cell.
    fn lay(&self, mesh: &mut NavMesh) {
        let mut edit = mesh.edit_obstacles();
        for y in 0..self.cells {
            for x in 0..self.cells {
                if self.is_blocked(x, y) {
                    let (x0, y0) = (x as i32 * self.size, y as i32 * self.size);
                    let shape = block(x0, y0, x0 + self.size, y0 + self.size);
                    edit.add(&shape, ObstacleKind::Blocked).unwrap();
                }
            }
        }
    }

    /// Whether the corner of the grid `x` cells and `y` cells from the
    /// south-west is where two blocked cells meet, corner to corner, with
    /// free ground in the other two.
    fn is_pinch(&self, x: usize, y: usize) -> bool {
        if x == 0 || y == 0 || x >= self.cells || y >= self.cells {
            return false;
        }
        let south_west = self.is_blocked(x - 1, y - 1);
        let south_east = self.is_blocked(x, y - 1);
        let north_west = self.is_blocked(x - 1, y);
        let north_east = self.is_blocked(x, y);
        (south_west && north_east && !north_west && !south_east)
            || (north_west && south_east && !south_west && !north_east)
    }

    /// The same grid with a block taken away at each corner where two blocks
    /// meet, until there is none.
    fn opened(&self) -> Self {
        let mut open = Self {
            size: self.size,
            cells: self.cells,
            blocked: self.blocked.clone(),
            seam: self.seam,
        };
        while let Some((x, y)) = (1..self.cells)
            .flat_map(|y| (1..self.cells).map(move |x| (x, y)))
            .find(|&(x, y)| open.is_pinch(x, y))
        {
            let south_west = open.is_blocked(x - 1, y - 1);
            let gone = if south_west {
                (x - 1, y - 1)
            } else {
                (x - 1, y)
            };
            open.blocked[gone.1 * open.cells + gone.0] = false;
        }
        open
    }

    /// The corners of the grid where two blocks meet, as points.
    fn pinches(&self) -> Vec<Point> {
        let corner = |x: usize, y: usize| p(x as i32 * self.size, y as i32 * self.size);
        let all = (1..self.cells).flat_map(|y| (1..self.cells).map(move |x| (x, y)));
        all.filter(|&(x, y)| self.is_pinch(x, y))
            .map(|(x, y)| corner(x, y))
            .collect()
    }

    /// Whether `q` is within 2 mm of a corner where two blocks meet, inside
    /// a polygon of the mesh and not on a seam between two.
    fn at_a_pinch(&self, q: Point) -> bool {
        let nearest = |v: i32| (v + self.size / 2).div_euclid(self.size);
        let (x, y) = (nearest(q.x), nearest(q.y));
        let corner = p(x * self.size, y * self.size);
        let on_a_seam = self
            .seam
            .is_some_and(|line| corner.x == line || corner.y == line);
        x >= 0
            && y >= 0
            && !on_a_seam
            && dist_sq(q, corner) <= 4
            && self.is_pinch(x as usize, y as usize)
    }
}

/// A mesh of four squares of 10 m, two by two, over the same 20 m.
fn four_squares() -> NavMesh {
    let vertices: Vec<Point> = (0..9)
        .map(|i| p((i % 3) * 10 * M, (i / 3) * 10 * M))
        .collect();
    let squares = [[0, 1, 4, 3], [1, 2, 5, 4], [3, 4, 7, 6], [4, 5, 8, 7]];
    NavMesh::from_polygons(&vertices, &squares).unwrap()
}

/// Makes `starts` walks of four moves each, from near the corners of the grid
/// and across them, and returns what each move did: a failure message, if the
/// unit did not walk it, and whether it ended at a place where two blocks meet.
fn walks_across_corners(
    mesh: &NavMesh,
    blocks: &Blocks,
    rng: &mut Rng,
    starts: usize,
) -> Vec<(Result<(), String>, bool)> {
    let pinches = blocks.pinches();
    let inner = blocks.cells - 1;
    let mut moves = Vec::new();
    for _ in 0..starts {
        // Three walks in four are at a corner where two blocks meet.
        let corner = if !pinches.is_empty() && rng.below(4) != 0 {
            pinches[rng.below(pinches.len())]
        } else {
            let (x, y) = (1 + rng.below(inner), 1 + rng.below(inner));
            p(x as i32 * blocks.size, y as i32 * blocks.size)
        };
        let across = |q: Point| p(2 * corner.x - q.x, 2 * corner.y - q.y);
        let Some(start) = mesh.nearest(near(rng, corner, 400), 0) else {
            continue;
        };
        if start.point == corner {
            continue;
        }
        // Across the corner, or at it, or a little off it.
        let first = match rng.below(4) {
            0 => corner,
            1 | 2 => across(start.point),
            _ => near(rng, across(start.point), 3),
        };
        let mut at = start;
        for step in 0..4 {
            let aim = match (step, rng.below(3)) {
                (0, _) | (_, 0) => first,
                (_, 1) => across(at.point),
                _ => near(rng, at.point, 500),
            };
            let end = mesh.move_along(at, aim);
            moves.push((walked(mesh, at, aim, end), blocks.at_a_pinch(end.point)));
            at = end;
        }
    }
    moves
}

/// What the moves of [`walks_across_corners`] came to: how many there were,
/// how many ended at a corner where two blocks meet inside a polygon, how
/// many were not walks, and the first of those.
struct Walks {
    moves: usize,
    at_a_pinch: usize,
    wrong: usize,
    first_wrong: Option<String>,
}

impl Walks {
    /// Fails the test, saying what the first wrong move was, if there was one.
    fn assert_all_walked(self) {
        if let Some(first) = self.first_wrong {
            panic!(
                "{} of {} moves were not walks. The first: {first}",
                self.wrong, self.moves
            );
        }
    }
}

/// [`walks_across_corners`] over each kind of mesh, one polygon or four, and
/// each size of block, three random grids of each: with `open` set, grids with
/// a block taken away at every corner where two meet.
fn sweep_grids(open: bool) -> Walks {
    let mut all = Walks {
        moves: 0,
        at_a_pinch: 0,
        wrong: 0,
        first_wrong: None,
    };
    for (name, seam) in [("one polygon", None), ("four polygons", Some(10 * M))] {
        for size in [M, 2 * M] {
            for seed in 1..=3_u64 {
                let mut rng = Rng(0x0b10_c000 + seed * 1000 + size as u64);
                let mut blocks = Blocks::random(&mut rng, size, 30, seam);
                if open {
                    blocks = blocks.opened();
                }
                let mut mesh = if seam.is_some() {
                    four_squares()
                } else {
                    field()
                };
                blocks.lay(&mut mesh);
                let what = format!("{name}, blocks of {size} mm, seed {seed}");
                for (walk, at_a_pinch) in walks_across_corners(&mesh, &blocks, &mut rng, 250) {
                    all.moves += 1;
                    all.at_a_pinch += usize::from(at_a_pinch);
                    if let Err(wrong) = walk {
                        all.wrong += 1;
                        all.first_wrong.get_or_insert(format!("{what}: {wrong}"));
                    }
                }
            }
        }
    }
    all
}

#[test]
fn moves_across_corners_of_blocks_that_meet_corner_to_corner_never_take_a_way_round() {
    // The fault: a unit that was walked at a corner where two blocks meet
    // slipped between them, and had a way round of some metres to get back,
    // or none.
    let all = sweep_grids(false);
    // The walks do come to those corners, so that they can show a pass.
    assert!(
        all.at_a_pinch > 1000,
        "{} of {} moves ended at a corner where two blocks meet",
        all.at_a_pinch,
        all.moves
    );
    all.assert_all_walked();
}

#[test]
fn moves_across_corners_of_blocks_that_do_not_meet_are_walked_in_full() {
    // The same walks over the same grids with a block taken away at each
    // corner where two meet: here there is no way between, and every move is
    // a walk. With no such corner the check by route finds nothing wrong, so
    // what it guards against above is at the corners.
    let all = sweep_grids(true);
    assert_eq!(all.at_a_pinch, 0);
    assert!(all.moves > 5000, "{} moves", all.moves);
    all.assert_all_walked();
}

#[test]
fn two_polygons_that_touch_at_a_corner_are_still_not_passed() {
    // There was no fault here, and nothing may change: the results below
    // were recorded before a move's end was kept off a point that reads as
    // another side. The two polygons touch only at the corner (1 m, 1 m) of
    // the map, where two blocked cells meet, and a `Location` says which of
    // them a unit is on, so the corner is on both.
    let map = Map::drawn(&["...", ".#.", "#.G"]);
    let mesh = map.navmesh();
    let corner = map.corner(1, 1);
    assert_eq!(corner, p(M, M));
    let (low, high) = (PolyId(0), PolyId(1));
    assert_eq!(mesh.locate_all(corner), [low, high]);
    assert!(mesh.neighbors(low).all(|other| other != Some(high)));

    // Where each move from a polygon, aimed at or through the corner or at
    // the other polygon, ends. It stays on its own polygon; at the corner it
    // stays at the corner, or slides along the wall.
    let (hx, hy) = (p(500, 1500), p(800, 1200));
    let (lx, ly) = (p(1500, 500), p(1200, 800));
    let cases = [
        // From inside the higher polygon.
        (high, hx, p(1500, 500), corner),
        (high, hx, corner, corner),
        (high, hy, p(1250, 750), corner),
        (high, p(250, 1750), p(2000, 0), corner),
        (high, p(1000, 1500), p(1000, 500), corner),
        (high, p(500, 1000), p(1500, 1000), corner),
        // From inside the lower one.
        (low, lx, p(500, 1500), corner),
        (low, lx, corner, corner),
        (low, ly, p(750, 1250), corner),
        (low, p(1750, 250), p(0, 2000), corner),
        (low, p(1000, 500), p(1000, 1500), corner),
        (low, p(1500, 1000), p(500, 1000), corner),
        // From the corner as a point of the higher polygon: it walks away
        // into its own, and does not enter the other.
        (high, corner, p(500, 1500), p(500, 1500)),
        (high, corner, p(1500, 500), corner),
        (high, corner, p(500, 500), p(500, 1000)),
        (high, corner, p(1500, 1500), p(1000, 1500)),
        (high, corner, p(1000, 500), corner),
        (high, corner, p(1500, 1000), corner),
        (high, corner, p(0, 0), p(0, 1000)),
        (high, corner, p(2000, 2000), p(1000, 2000)),
        // And from the corner as a point of the lower one.
        (low, corner, p(1500, 500), p(1500, 500)),
        (low, corner, p(500, 1500), corner),
        (low, corner, p(500, 500), p(1000, 500)),
        (low, corner, p(1500, 1500), p(1500, 1000)),
        (low, corner, p(500, 1000), corner),
        (low, corner, p(1000, 1500), corner),
        (low, corner, p(0, 0), p(1000, 0)),
        (low, corner, p(2000, 2000), p(2000, 1000)),
    ];
    for (poly, from, to, ends) in cases {
        let start = on(poly, from);
        let end = mesh.move_along(start, to);
        assert_eq!(end, on(poly, ends), "{poly:?} {from:?} toward {to:?}");
        // So it did not pass, and it did not go a longer way than it was
        // aimed to.
        check_walked(&mesh, start, to, end, "at a corner of two polygons");
    }
}

// ------------------------------- the same at any angle, where corners round
//
// Where the walls run at any angle, the corners of the pieces of ground are
// rounded to the millimetre, and a corner a millimetre out from a meeting
// point is a way through it. These maps are drawn at random round one point:
// convex obstacles with a corner there, or a side through it.

/// A direction from a meeting point, or a way along the ground.
type Ray = (i64, i64);

fn turn(a: Ray, b: Ray) -> i64 {
    a.0 * b.1 - a.1 * b.0
}

/// Which of two directions comes first counter-clockwise from the x axis.
fn by_angle(a: &Ray, b: &Ray) -> std::cmp::Ordering {
    let half = |d: Ray| u8::from(d.1 < 0 || (d.1 == 0 && d.0 < 0));
    half(*a).cmp(&half(*b)).then(0.cmp(&turn(*a, *b)))
}

/// Obstacles that meet at `at`, and for each the directions from `at` of the
/// two walls its blocked ground lies between, counter-clockwise.
struct Meeting {
    at: Point,
    shapes: Vec<Vec<Point>>,
    cones: Vec<(Ray, Ray)>,
}

impl Meeting {
    fn from(&self, q: Point) -> Ray {
        (i64::from(q.x - self.at.x), i64::from(q.y - self.at.y))
    }

    /// Which of the open sectors round the point lies in the direction of
    /// `q`, named by the cone it follows. A direction inside a cone, as a
    /// rounded corner of a route can be, counts as its nearer wall.
    fn side(&self, q: Point) -> Option<usize> {
        let d = self.from(q);
        let length = |r: Ray| (r.0 * r.0 + r.1 * r.1).isqrt();
        let inside = |&&(a, b): &&(Ray, Ray)| turn(a, d) > 0 && turn(d, b) > 0;
        let d = match self.cones.iter().find(inside) {
            Some(&(a, b)) if turn(a, d) * length(b) < turn(d, b) * length(a) => a,
            Some(&(_, b)) => b,
            None => d,
        };
        // The wall last passed, going round counter-clockwise to `d`.
        let ends = || self.cones.iter().map(|&(_, b)| b).enumerate();
        let before = ends().filter(|(_, b)| by_angle(b, &d).is_le());
        let last = |(_, a): &(usize, Ray), (_, b): &(usize, Ray)| by_angle(a, b);
        before
            .max_by(last)
            .or_else(|| ends().max_by(last))
            .map(|(i, _)| i)
    }

    /// Which of the open sectors round the point `q` is in: `None` within
    /// 4 mm of the point, within 3 mm of a wall, inside an obstacle, or
    /// further than 1.4 m out.
    fn sector(&self, q: Point) -> Option<usize> {
        let d = self.from(q);
        if !(17..1_960_000).contains(&(d.0 * d.0 + d.1 * d.1)) {
            return None;
        }
        let near =
            |w: Ray| w.0 * d.0 + w.1 * d.1 > 0 && turn(w, d).pow(2) <= 9 * (w.0 * w.0 + w.1 * w.1);
        let inside = |&(a, b): &(Ray, Ray)| {
            turn(a, d) >= 0 && (turn(a, b) == 0 || turn(d, b) >= 0) || near(a) || near(b)
        };
        if self.cones.iter().any(inside) {
            return None;
        }
        self.side(q)
    }

    /// The place `along` millimetres out on one of the walls.
    fn on_a_wall(&self, rng: &mut Rng, along: i64) -> Point {
        let (a, b) = self.cones[rng.below(self.cones.len())];
        let wall = if rng.below(2) == 0 { a } else { b };
        let length = (wall.0 * wall.0 + wall.1 * wall.1).isqrt();
        p(
            self.at.x + (wall.0 * along / length) as i32,
            self.at.y + (wall.1 * along / length) as i32,
        )
    }
}

/// A random whole number from `-reach` to `reach`.
fn within(rng: &mut Rng, reach: i32) -> i32 {
    rng.below(2 * reach as usize + 1) as i32 - reach
}

fn out(at: Point, ray: Ray) -> Point {
    p(at.x + ray.0 as i32, at.y + ray.1 as i32)
}

/// `count` obstacles, triangles or four-sided, with a corner each at a point
/// on a field, or `None` if the draw is no good. With `in_line`, the second
/// wall of the first is all but in line with the first wall of the second.
fn corners_at_a_point(rng: &mut Rng, count: usize, in_line: bool) -> Option<Meeting> {
    let at = p(10_000 + within(rng, 2000), 10_000 + within(rng, 2000));
    let mut rays: Vec<Ray> = (0..2 * count)
        .map(|_| (i64::from(within(rng, 6000)), i64::from(within(rng, 6000))))
        .collect();
    if in_line {
        let w = rays[1];
        rays[2] = (
            -w.0 + i64::from(within(rng, 60)),
            -w.1 + i64::from(within(rng, 60)),
        );
    }
    rays.sort_by(by_angle);
    let length = |r: Ray| (r.0 * r.0 + r.1 * r.1).isqrt();
    let (mut shapes, mut cones) = (Vec::new(), Vec::new());
    for i in 0..count {
        let (a, b) = (rays[2 * i], rays[2 * i + 1]);
        let next = rays[(2 * i + 2) % rays.len()];
        // Each ray long, each cone less than half a turn, a gap before the
        // next one, and the far side well away from the point.
        let far = (b.0 - a.0, b.1 - a.1);
        let close =
            b.0 * next.0 + b.1 * next.1 > 0 && turn(b, next).abs() * 12 < length(b) * length(next);
        if length(a) < 3000 || length(b) < 3000 || turn(a, b) <= 0 || close {
            return None;
        }
        if turn(a, b) < 1500 * length(far) {
            return None;
        }
        let mut shape = vec![at, out(at, a)];
        if rng.below(2) == 0 {
            shape.push(out(at, (3 * (a.0 + b.0) / 4, 3 * (a.1 + b.1) / 4)));
        }
        shape.push(out(at, b));
        shapes.push(shape);
        cones.push((a, b));
    }
    Some(Meeting { at, shapes, cones })
}

/// A triangle with a side through a point, at any slope, and another with a
/// corner there.
fn corner_on_a_side(rng: &mut Rng) -> Option<Meeting> {
    let at = p(10_000 + within(rng, 2000), 10_000 + within(rng, 2000));
    let d = (i64::from(within(rng, 50)), i64::from(within(rng, 50)));
    let (back, on) = (60 + rng.below(60) as i64, 60 + rng.below(60) as i64);
    if d.0 * d.0 + d.1 * d.1 < 45 * 45 {
        return None;
    }
    let left = (-d.1 * 90, d.0 * 90);
    let side = vec![
        out(at, (-back * d.0, -back * d.1)),
        out(at, (on * d.0, on * d.1)),
        out(at, left),
    ];
    let mut draw = || (i64::from(within(rng, 6000)), i64::from(within(rng, 6000)));
    let (a, b) = (draw(), draw());
    // Both right of the side's line, and counter-clockwise.
    let length = |r: Ray| (r.0 * r.0 + r.1 * r.1).isqrt();
    if turn(d, a) >= -600 * length(d) || turn(d, b) >= -600 * length(d) || turn(a, b) <= 0 {
        return None;
    }
    if length(a) < 3000 || length(b) < 3000 || turn(a, b) < 1500 * length((b.0 - a.0, b.1 - a.1)) {
        return None;
    }
    Some(Meeting {
        at,
        shapes: vec![side, vec![at, out(at, a), out(at, b)]],
        cones: vec![(d, (-d.0, -d.1)), (a, b)],
    })
}

/// Unit moves from one sector at another: to it, along a wall of it, through
/// the point, and to the point and on. Panics with `name` if one gets there,
/// if a straight walk does, or if a route goes through the point. Returns how
/// many of the units came to the point.
fn pass_at_the_point(mesh: &NavMesh, meeting: &Meeting, rng: &mut Rng, name: &str) -> usize {
    let mut came = 0;
    for _ in 0..40 {
        let reach = [60, 800, 800][rng.below(3)];
        let start = near(rng, meeting.at, reach);
        let (Some(own), Some(from)) = (meeting.sector(start), mesh.nearest(start, 0)) else {
            continue;
        };
        let aimed = rng.below(4);
        let to = match aimed {
            // Anywhere near.
            0 => near(rng, meeting.at, reach),
            // Through the point, to as far the other side of it.
            1 => {
                let across = p(2 * meeting.at.x - start.x, 2 * meeting.at.y - start.y);
                near(rng, across, 1)
            }
            // Along a wall, to within 2 mm of it, and to it by the point.
            _ => {
                let along = 5 + rng.below(500) as i64;
                let on = meeting.on_a_wall(rng, along);
                if aimed == 2 { near(rng, on, 2) } else { on }
            }
        };
        let there = meeting.sector(to);
        if there.is_some_and(|there| there != own) {
            let what = format!("{name}: {start:?} to {to:?}");
            assert_eq!(mesh.line_of_sight(from, to), None, "{what}: seen");
            assert!(mesh.cast(from, to).is_err(), "{what}: cast");
            let goal = mesh.nearest(to, 0);
            if let Some(route) = goal.and_then(|goal| mesh.find_path_between(from, goal)) {
                // A route may bend at the point, to go round an obstacle,
                // but it comes away on the side it came in on.
                let at_it = |q: Point| dist_sq(q, meeting.at) <= 16;
                let mut came_in = None;
                for leg in route.points.windows(2) {
                    if !at_it(leg[0]) && at_it(leg[1]) {
                        came_in = meeting.side(leg[0]);
                    } else if at_it(leg[0]) && !at_it(leg[1]) {
                        assert!(
                            came_in.is_none() || came_in == meeting.side(leg[1]),
                            "{what}: the route is {:?}",
                            route.points
                        );
                    }
                }
            }
        }
        // Then step by step, unless it is a move within the sector.
        if there == Some(own) && aimed != 3 {
            continue;
        }
        let step = [3, 10, 50, 250, 2000][rng.below(5)];
        let (mut unit, mut by_the_point) = (from, aimed == 3);
        for _ in 0..400 {
            let goal = if by_the_point { meeting.at } else { to };
            let (dx, dy) = (goal.x - unit.point.x, goal.y - unit.point.y);
            let far = (i64::from(dx).pow(2) + i64::from(dy).pow(2)).isqrt().max(1);
            let next = if far <= i64::from(step) {
                goal
            } else {
                p(
                    unit.point.x + (i64::from(dx) * i64::from(step) / far) as i32,
                    unit.point.y + (i64::from(dy) * i64::from(step) / far) as i32,
                )
            };
            let end = mesh.move_along(unit, next);
            came += usize::from(dist_sq(end.point, meeting.at) <= 4);
            let stuck = end.point == unit.point;
            unit = end;
            assert!(
                meeting.sector(unit.point).is_none_or(|now| now == own),
                "{name}: from {start:?} toward {to:?} in steps of {step} mm, passed to {:?}",
                unit.point
            );
            if by_the_point && (stuck || unit.point == meeting.at) {
                by_the_point = false;
            } else if stuck || unit.point == to {
                break;
            }
        }
    }
    came
}

/// Lays the obstacles of a meeting on a field, in both orders, and tries to
/// pass it. Draws `maps` meetings from `draw`.
fn sweep_meetings(seed: u64, maps: usize, draw: impl Fn(&mut Rng) -> Option<Meeting>) {
    let mut rng = Rng(seed);
    let (mut laid, mut came) = (0, 0);
    while laid < maps {
        let Some(meeting) = draw(&mut rng) else {
            continue;
        };
        for reversed in [false, true] {
            let mut mesh = field();
            let mut shapes: Vec<&Vec<Point>> = meeting.shapes.iter().collect();
            if reversed {
                shapes.reverse();
            }
            let all = shapes
                .into_iter()
                .all(|shape| mesh.add_obstacle(shape, ObstacleKind::Blocked).is_ok());
            if !all {
                continue;
            }
            let name = format!("map {laid}, reversed {reversed}, {:?}", meeting.shapes);
            came += pass_at_the_point(&mesh, &meeting, &mut rng, &name);
        }
        laid += 1;
    }
    // The sweep does come to the point, so that it can show a pass.
    assert!(came > 5 * maps, "{came} moves ended at the point");
}

#[test]
fn walls_at_any_angle_that_meet_at_a_point_are_not_passed() {
    // The fault: on about one map in seven a unit pushed step by step passed
    // between the two, a straight walk saw through, or a route went through.
    sweep_meetings(0x6d_6565_7401, 60, |rng| corners_at_a_point(rng, 2, false));
    sweep_meetings(0x6d_6565_7402, 40, |rng| corners_at_a_point(rng, 3, false));
}

#[test]
fn walls_nearly_in_line_that_meet_at_a_point_are_not_passed() {
    // Where the lines of two walls are nearly one, a rounded corner can be
    // many millimetres along from where they cross.
    sweep_meetings(0x6d_6565_7403, 60, |rng| corners_at_a_point(rng, 2, true));
}

#[test]
fn a_corner_that_meets_the_middle_of_a_slanted_wall_is_not_passed() {
    sweep_meetings(0x6d_6565_7404, 400, corner_on_a_side);
}

/// Lays `shapes` in order, and in reverse, on a square of 40 m, and tries to
/// pass the point `at`, where those of them that have a corner there meet.
fn sweep_shapes(at: Point, shapes: &[Vec<Point>]) {
    let cones = shapes.iter().filter_map(|shape| {
        let i = shape.iter().position(|&corner| corner == at)?;
        let ray = |q: Point| (i64::from(q.x - at.x), i64::from(q.y - at.y));
        let n = shape.len();
        Some((ray(shape[(i + 1) % n]), ray(shape[(i + n - 1) % n])))
    });
    let meeting = Meeting {
        at,
        shapes: shapes.to_vec(),
        cones: cones.collect(),
    };
    let corners = [p(0, 0), p(40 * M, 0), p(40 * M, 40 * M), p(0, 40 * M)];
    for reversed in [false, true] {
        let mut mesh = NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]]).unwrap();
        let mut order: Vec<&Vec<Point>> = meeting.shapes.iter().collect();
        if reversed {
            order.reverse();
        }
        for shape in order {
            mesh.add_obstacle(shape, ObstacleKind::Blocked).unwrap();
        }
        let mut rng = Rng(0x6d_6565_7405 + u64::from(reversed));
        for _ in 0..10 {
            let name = format!("reversed {reversed}, {:?}", meeting.shapes);
            pass_at_the_point(&mesh, &meeting, &mut rng, &name);
        }
    }
}

#[test]
fn a_thin_tip_at_a_meeting_point_still_blocks() {
    // A tip so sharp that nothing of it is left, in whole millimetres, inside
    // a piece of ground it reaches into. Such a piece was left whole, with
    // ground through the tip.
    let at = p(22_125, 23_765);
    sweep_shapes(
        at,
        &[
            vec![at, p(29_818, 30_792), p(23_828, 25_322)],
            vec![at, p(18_432, 32_742), p(15_747, 27_770)],
        ],
    );
    let at = p(18_228, 20_181);
    sweep_shapes(
        at,
        &[
            vec![at, p(26_802, 28_937), p(25_531, 27_641)],
            vec![at, p(11_035, 26_300), p(14_217, 23_369)],
        ],
    );
}

#[test]
fn a_third_wall_close_by_a_meeting_point_does_not_open_it() {
    // A side of a third obstacle, carried on, cuts the ground a millimetre
    // or two from where the other two meet, so that corners are made beside
    // the point.
    let at = p(18_702, 23_175);
    sweep_shapes(
        at,
        &[
            vec![p(23_818, 22_520), p(25_802, 22_266), p(24_535, 23_838)],
            vec![p(15_702, 20_668), p(20_986, 17_147), at],
            vec![at, p(22_704, 20_449), p(21_674, 21_776)],
        ],
    );
    let at = p(19_398, 16_470);
    sweep_shapes(
        at,
        &[
            vec![p(25_720, 18_051), p(27_660, 18_536), p(25_908, 19_539)],
            vec![p(17_777, 11_103), p(26_059, 13_286), at],
            vec![at, p(23_255, 15_905), p(24_242, 17_310)],
        ],
    );
}

// ------------------------------------------------- the remainder of a slide

#[test]
fn a_slide_along_a_wall_changes_a_movers_remainder_by_under_three_millimetres() {
    // A wall at 45°, 2.1 m thick, whose south-east face runs from (3 m, 3 m)
    // to (17 m, 17 m).
    let mut mesh = field();
    let wall = [
        p(3000, 3000),
        p(17_000, 17_000),
        p(15_500, 18_500),
        p(1500, 4500),
    ];
    mesh.add_obstacle(&wall, ObstacleKind::Blocked).unwrap();
    let k = limits(200_000, u32::MAX, u32::MAX, Angle::HALF);
    // North-west, straight into the face, and 80° either way of that.
    let into = Angle::QUARTER + Angle(1 << 29);
    let spread = 954_437_176_u32;

    let mut rng = Rng(0x005e_11de);
    let (mut slides, mut wide) = (0, 0);
    for _ in 0..1000 {
        let along = 4000 + rng.below(10_000) as i32;
        let off = rng.below(200) as i32;
        let start = standing(&mesh, p(along + off, along - off));
        let speed = 1000 + rng.below(100_000) as u32;
        let mut mover = Mover::new(start, into);
        let mut want = Velocity::ZERO;
        for tick in 0..40 {
            if tick % 4 == 0 {
                let lean = Angle(rng.below(2 * spread as usize + 1) as u32);
                want = Velocity::of(into + lean - Angle(spread), speed);
            }
            let before = mover.at.point;
            let velocity = mover.step(&mesh, &k, want);
            let at = mover.at.point;
            // The change of its place in whole millimetres, which is all a
            // crowd shows, less the velocity: the change of the remainder.
            let off_x = i64::from(at.x - before.x) * 1000 - i64::from(velocity.x);
            let off_y = i64::from(at.y - before.y) * 1000 - i64::from(velocity.y);
            let squared = off_x * off_x + off_y * off_y;
            assert!(squared <= 2826 * 2826, "{off_x} {off_y} um at {at:?}");

            let (x, y) = mover.exact();
            let rest = [x - i64::from(at.x) * 1000, y - i64::from(at.y) * 1000];
            assert!(rest.iter().all(|r| r.abs() <= 999), "{rest:?} at {at:?}");
            // On the face of the wall, a move that did not go as the heading
            // and speed say is one that slid.
            let slid = velocity != Velocity::of(mover.heading, mover.speed)
                && (at.x - at.y).abs() <= 2
                && (3001..17_000).contains(&at.x);
            slides += usize::from(slid);
            // A free move leaves from -500 up to, but not including, 500.
            // Count the ticks that end with more.
            wide += usize::from(rest.iter().any(|r| !(-500..500).contains(r)));
        }
    }
    assert!(slides > 10_000, "{slides} slide ticks");
    assert!(wide > 0, "no remainder of half a millimetre or more");
}

// ------------------------------------------------------ a wall that bends

/// The point where the wall of [`bent`] and of [`notch`] bends.
const BEND: Point = Point::new(10_000, 20_000);

/// The point `(x, y)` from the bend, turned and mirrored in the `way`th of the
/// eight ways.
fn turned(way: u8, x: i32, y: i32) -> Point {
    let (x, y) = if way & 4 != 0 { (y, x) } else { (x, y) };
    let x = if way & 1 != 0 { -x } else { x };
    let y = if way & 2 != 0 { -y } else { y };
    p(BEND.x + x, BEND.y + y)
}

/// A mesh whose corners are given from the bend, turned the `way`th way.
fn turned_mesh(way: u8, corners: &[(i32, i32)], polygons: &[&[u32]]) -> NavMesh {
    let vertices: Vec<Point> = corners.iter().map(|&(x, y)| turned(way, x, y)).collect();
    let mut polygons: Vec<Vec<u32>> = polygons.iter().map(|polygon| polygon.to_vec()).collect();
    // A mirrored polygon winds the other way.
    if way.count_ones() % 2 == 1 {
        polygons.iter_mut().for_each(|polygon| polygon.reverse());
    }
    NavMesh::from_polygons(&vertices, &polygons).unwrap()
}

/// Ground with a wall along its north side that bends a little at the
/// [`BEND`], turned the `way`th way. East of the bend the wall falls 2 mm in
/// 9 m, so for more than 2 m of it the nearest millimetre to a point of the
/// wall is north of it, off the ground. With `split`, two polygons meet at the
/// bend, where the ground is a little more than a half turn round; without it
/// the ground is one convex polygon, a little less than a half turn round
/// there.
fn bent(way: u8, split: bool) -> NavMesh {
    if split {
        let corners = [
            (-9000, 19),
            (-9000, -5000),
            (0, -6000),
            (0, 0),
            (9000, -5000),
            (9000, -2),
        ];
        turned_mesh(way, &corners, &[&[0, 1, 2, 3], &[3, 2, 4, 5]])
    } else {
        let corners = [
            (0, 0),
            (-9000, 1),
            (-9000, -5000),
            (9000, -5000),
            (9000, -2),
        ];
        turned_mesh(way, &corners, &[&[0, 1, 2, 3, 4]])
    }
}

/// Ground with a notch in its north side, its bottom at the [`BEND`]: the
/// walls go up from there, to the west steeply and to the east at just under
/// half a right angle, and the notch between them is less than a right angle
/// wide.
fn notch(way: u8) -> NavMesh {
    let corners = [
        (-9000, 10_000),
        (-9000, -5000),
        (0, -6000),
        (0, 0),
        (9000, -5000),
        (9000, 8997),
    ];
    turned_mesh(way, &corners, &[&[0, 1, 2, 3], &[3, 2, 4, 5]])
}

/// Runs one unit, with no crowd, along `points`, facing along the first leg,
/// until it arrives. It must arrive not much later than a unit that goes
/// straight along the route at top speed, and stay on the ground.
fn walk_along(mesh: &NavMesh, points: &[Point], top: u32, turning: Turning) {
    let limits = Kinematics {
        turning,
        ..Kinematics::per_second(500, top, top, 2 * top, 6_000, 20)
    };
    let settings = FollowSettings {
        stall_ticks: 100,
        ..FollowSettings::default()
    };
    let length: i64 = points.windows(2).map(|leg| dist(leg[0], leg[1])).sum();
    let at_top_speed = (length * 20 / i64::from(top)) as u64;
    let (first, next) = (points[0], points[1]);
    let facing = Angle::of(i64::from(next.x - first.x), i64::from(next.y - first.y)).unwrap();
    let mut mover = Mover::new(mesh.nearest(first, 0).unwrap(), facing);
    let mut follow = Follow::through(points.to_vec());
    for tick in 0..at_top_speed * 5 / 4 + 60 {
        mover.step(mesh, &limits, follow.want(&mover, &limits));
        let here = mover.at.point;
        assert!(mesh.locate(here).is_some(), "off the ground at {here:?}");
        match follow.update(mesh, &mover, &settings, tick) {
            Some(Status::Arrived) => return,
            Some(status) => panic!("{status:?} at {here:?} on {points:?}"),
            None => {}
        }
    }
    panic!("too slow: at {:?} on {points:?}", mover.at.point);
}

#[test]
fn a_unit_follows_a_wall_on_from_the_point_where_it_bends() {
    let drive = Turning::Driving {
        pivot: Angle::QUARTER,
    };
    for way in 0..8 {
        for split in [false, true] {
            let mesh = bent(way, split);
            let end = turned(way, 9000, -2);
            // A point just under the wall west of the bend.
            let start = turned(way, -6000, if split { 12 } else { 0 });
            let found = mesh.find_path(start, end, 0).unwrap().points;
            for points in [vec![BEND, end], vec![start, BEND, end], found] {
                for top in [200, 2_000, 11_000] {
                    for turning in [Turning::Slowing, drive] {
                        walk_along(&mesh, &points, top, turning);
                    }
                }
            }
        }
    }
}

#[test]
fn a_crowd_takes_a_unit_on_from_the_point_where_a_wall_bends() {
    for way in 0..8 {
        for split in [false, true] {
            let mesh = bent(way, split);
            let end = turned(way, 9000, -2);
            let at = mesh.nearest(BEND, 0).unwrap();
            let mut crowd = Crowd::new(CrowdSettings::default());
            let spec = AgentSpec {
                layer: 0,
                limits: Kinematics::per_second(500, 2_000, 2_000, 4_000, 6_000, 20),
                weight: 1,
            };
            let unit = crowd.add(spec, at, Angle::ZERO);
            let path = mesh.find_path_between(at, mesh.nearest(end, 0).unwrap());
            assert!(crowd.set_route(unit, Follow::new(path.unwrap())));
            let mut events = Vec::new();
            // 9 m at 2 m a second is 90 ticks.
            for _ in 0..150 {
                crowd.tick(&[&mesh], &mut events);
                let stalled = |event: &Event| matches!(event, Event::Stalled { .. });
                assert!(!events.iter().any(stalled), "way {way}, split {split}");
            }
            let view = crowd.agent(unit).unwrap();
            assert_eq!(
                view.status,
                Some(Status::Arrived),
                "way {way}, split {split}"
            );
        }
    }
}

#[test]
fn a_line_along_a_wall_from_where_it_bends_hits_that_wall() {
    // A line to the nearest millimetre to a point of the wall east of the bend
    // leaves the ground at the bend. What it hits is that wall: not the opening
    // into the other polygon, and not the wall behind the bend, which it leaves
    // the ground by at the same point.
    for way in 0..8 {
        for split in [false, true] {
            let mesh = bent(way, split);
            let end = turned(way, 9000, -2);
            let on_the_way = turned(way, 900, 0);
            let at = mesh.nearest(BEND, 0).unwrap();
            let hit = mesh.cast(at, on_the_way).unwrap_err();
            assert_eq!(hit.at.point, BEND);
            let ends = [hit.wall.0, hit.wall.1];
            assert!(
                ends.contains(&BEND) && ends.contains(&end),
                "way {way}, split {split}: {ends:?}"
            );
        }
    }
}

#[test]
fn a_unit_at_the_bottom_of_a_notch_goes_up_the_side_its_route_takes() {
    // A move along the eastern wall also leans on along the western one, which
    // the unit must not climb.
    for way in 0..8 {
        let mesh = notch(way);
        let end = turned(way, 9000, 8997);
        for top in [200, 2_000, 11_000] {
            walk_along(&mesh, &[BEND, end], top, Turning::Slowing);
        }
    }
}
