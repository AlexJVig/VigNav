//! Rough timings of the calls a game makes every tick.
//!
//! ```text
//! cargo run --release --example timing
//! ```
//!
//! The mesh is a grid of 4 m squares with a fifth of them missing, about the
//! size of a large shipped map. The numbers are for comparing one change
//! with another on the same machine, not for quoting.
//!
//! Each time is the best of several tries, so that it shows the work a call
//! does and not the moments the operating system gave the core to other
//! programs. On a busy machine one try can take a hundred times as long.
//!
//! Counting allocations takes a global allocator that counts, which is
//! `unsafe` to write; the crate itself has none.
#![allow(unsafe_code)]

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Instant;

use vignav::geom::dist;
use vignav::{
    AgentId, AgentSpec, Angle, Crowd, CrowdSettings, Event, Follow, FollowSettings, Kinematics,
    Layer, Location, Mover, NavMesh, ObstacleKind, Path, Point, Status, Terrain, Turning, assign,
};

// The town and the order of the last crowd line are the ones the tests use.
#[path = "../tests/suite/town_map.rs"]
mod town_map;

/// How many times the program has asked for memory.
static ALLOCATIONS: AtomicU64 = AtomicU64::new(0);

/// The system allocator, counting what is asked of it.
struct Counting;

// SAFETY: every call goes straight to the system allocator, which is what
// the contract of `GlobalAlloc` asks of it; the counter is only read.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        ALLOCATIONS.fetch_add(1, Ordering::Relaxed);
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        ALLOCATIONS.fetch_add(1, Ordering::Relaxed);
        unsafe { System.realloc(ptr, layout, new_size) }
    }
}

#[global_allocator]
static COUNTING: Counting = Counting;

const COLS: usize = 64;
const ROWS: usize = 52;
const CELL: i32 = 4000;

struct Rng(u64);

impl Rng {
    fn below(&mut self, n: usize) -> usize {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        ((self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 33) % n as u64) as usize
    }
}

/// Does `work` a few times and returns what it made and its least time, in
/// milliseconds.
fn best_of<T>(tries: usize, mut work: impl FnMut() -> T) -> (T, f64) {
    let mut best = (None, f64::MAX);
    for _ in 0..tries {
        let began = Instant::now();
        let made = work();
        let millis = began.elapsed().as_secs_f64() * 1e3;
        best = (Some(made), best.1.min(millis));
    }
    (best.0.expect("at least one try"), best.1)
}

fn main() {
    let mut rng = Rng(0x9E37_79B9_7F4A_7C15);
    let vertices: Vec<Point> = (0..(COLS + 1) * (ROWS + 1))
        .map(|i| {
            Point::new(
                (i % (COLS + 1)) as i32 * CELL,
                (i / (COLS + 1)) as i32 * CELL,
            )
        })
        .collect();
    let corner = |x: usize, y: usize| (y * (COLS + 1) + x) as u32;
    let mut polygons = Vec::new();
    for y in 0..ROWS {
        for x in 0..COLS {
            if rng.below(5) != 0 {
                polygons.push([
                    corner(x, y),
                    corner(x + 1, y),
                    corner(x + 1, y + 1),
                    corner(x, y + 1),
                ]);
            }
        }
    }

    let (mut mesh, millis) = best_of(3, || NavMesh::from_polygons(&vertices, &polygons).unwrap());
    println!("{} polygons built in {millis:.2} ms", mesh.polygon_count());

    let anywhere = |rng: &mut Rng| {
        Point::new(
            rng.below(COLS * CELL as usize) as i32,
            rng.below(ROWS * CELL as usize) as i32,
        )
    };
    let nearby = |rng: &mut Rng, from: Point| {
        let step = |rng: &mut Rng| rng.below(60_000) as i32 - 30_000;
        Point::new(from.x + step(rng), from.y + step(rng))
    };
    let far: Vec<(Point, Point)> = (0..4000)
        .map(|_| (anywhere(&mut rng), anywhere(&mut rng)))
        .collect();
    let near: Vec<(Point, Point)> = (0..4000)
        .map(|_| {
            let from = anywhere(&mut rng);
            (from, nearby(&mut rng, from))
        })
        .collect();

    let time = |label: &str, mesh: &NavMesh, queries: &[(Point, Point)]| {
        let mut micros: Vec<f64> = queries
            .iter()
            .map(|&(start, goal)| {
                let best = (0..3).map(|_| {
                    let began = Instant::now();
                    std::hint::black_box(mesh.find_path(start, goal, 3000).ok());
                    began.elapsed().as_secs_f64() * 1e6
                });
                best.fold(f64::MAX, f64::min)
            })
            .collect();
        micros.sort_by(f64::total_cmp);
        let at = |q: usize| micros[micros.len() * q / 100];
        println!(
            "{label}: median {:.2} us, 95th percentile {:.2} us",
            at(50),
            at(95)
        );
    };
    time("far routes ", &mesh, &far);
    time("near routes", &mesh, &near);

    // Six hundred small obstacles at once, as when a town is loaded.
    let shapes: Vec<[Point; 4]> = (0..600)
        .map(|_| {
            let at = anywhere(&mut rng);
            let (w, h) = (500 + rng.below(3000) as i32, 500 + rng.below(3000) as i32);
            [
                at,
                Point::new(at.x + w, at.y),
                Point::new(at.x + w, at.y + h),
                Point::new(at.x, at.y + h),
            ]
        })
        .collect();
    let bare = mesh.clone();
    let mut millis = f64::MAX;
    for _ in 0..3 {
        mesh = bare.clone();
        let began = Instant::now();
        let mut edit = mesh.edit_obstacles();
        for shape in &shapes {
            edit.add(shape, ObstacleKind::Blocked).unwrap();
        }
        drop(edit);
        millis = millis.min(began.elapsed().as_secs_f64() * 1e3);
    }
    println!("600 obstacles laid at once in {millis:.2} ms");
    // A copy of the mesh as it is here, for the cost areas below.
    let mut obstructed = mesh.clone();

    // One more, on and off again, as when a unit stops and starts. Each
    // shape is laid and lifted once a round and keeps its best time. Tries
    // of one shape in a row would share one core for one stretch of time,
    // so a slow core or a pause would spoil them all.
    let moved: Vec<[Point; 4]> = shapes
        .iter()
        .take(200)
        .map(|shape| shape.map(|q| Point::new(q.x + 1700, q.y + 900)))
        .collect();
    let mut micros = vec![f64::MAX; moved.len()];
    for _ in 0..5 {
        for (best, shape) in micros.iter_mut().zip(&moved) {
            let began = Instant::now();
            let id = mesh.add_obstacle(shape, ObstacleKind::Avoid).unwrap();
            mesh.remove_obstacle(id);
            *best = best.min(began.elapsed().as_secs_f64() * 1e6 / 2.0);
        }
    }
    micros.sort_by(f64::total_cmp);
    println!(
        "one obstacle on or off: median {:.1} us, 95th percentile {:.1} us, worst {:.1} us",
        micros[100], micros[190], micros[199]
    );

    time("far routes  among obstacles", &mesh, &far);
    time("near routes among obstacles", &mesh, &near);

    // Cost areas, on copies of the mesh with the 600 obstacles and with a
    // generator of their own, so that the mesh and the random numbers that the
    // rest of the example reads are as they would be without these lines.
    // Three hundred shapes of the kind and size of the 600 are laid at once,
    // at a cost of 3000, as the 600 were.
    let mut shape_rng = Rng(0xC057_A12E_A5ED_0001);
    let areas: Vec<[Point; 4]> = (0..300)
        .map(|_| {
            let at = anywhere(&mut shape_rng);
            let (w, h) = (
                500 + shape_rng.below(3000) as i32,
                500 + shape_rng.below(3000) as i32,
            );
            [
                at,
                Point::new(at.x + w, at.y),
                Point::new(at.x + w, at.y + h),
                Point::new(at.x, at.y + h),
            ]
        })
        .collect();
    let mut costed = obstructed.clone();
    let mut millis = f64::MAX;
    for _ in 0..3 {
        costed = obstructed.clone();
        let began = Instant::now();
        let mut edit = costed.edit_obstacles();
        for shape in &areas {
            edit.add(shape, ObstacleKind::Costly(3000)).unwrap();
        }
        drop(edit);
        millis = millis.min(began.elapsed().as_secs_f64() * 1e3);
    }
    println!("300 cost areas laid at once over the 600 obstacles in {millis:.2} ms");

    // One cost area on and off again, as one obstacle was, with the same
    // shapes in the same places on the mesh as it was before the obstacle
    // went on and off: the 600 obstacles and no cost area.
    let mut micros = vec![f64::MAX; moved.len()];
    for _ in 0..5 {
        for (best, shape) in micros.iter_mut().zip(&moved) {
            let began = Instant::now();
            let id = obstructed
                .add_obstacle(shape, ObstacleKind::Costly(3000))
                .unwrap();
            obstructed.remove_obstacle(id);
            *best = best.min(began.elapsed().as_secs_f64() * 1e6 / 2.0);
        }
    }
    micros.sort_by(f64::total_cmp);
    println!(
        "one cost area on or off: median {:.1} us, 95th percentile {:.1} us, worst {:.1} us",
        micros[100], micros[190], micros[199]
    );
    drop(obstructed);

    // The routes of the two lines above, with the same pairs, over the
    // obstacles and the cost areas.
    time("far routes  among obstacles and cost areas", &costed, &far);
    time("near routes among obstacles and cost areas", &costed, &near);
    drop(costed);

    // Generation: a 900 m square map of 3 m cells with rocky patches on it,
    // for units that need 2 m round them.
    let mut terrain = Terrain::new(Point::new(0, 0), 3000, 300, 300).unwrap();
    for _ in 0..700 {
        let (x0, y0) = (rng.below(300), rng.below(300));
        let (wide, high) = (1 + rng.below(6), 1 + rng.below(6));
        for y in y0..(y0 + high).min(300) {
            for x in x0..(x0 + wide).min(300) {
                terrain.set_blocked(x, y, true);
            }
        }
    }
    for (radius, resolution) in [(0, 3000), (2000, 500), (2000, 250)] {
        let (ground, millis) = best_of(3, || {
            terrain.generate(&Layer::new(radius, resolution)).unwrap()
        });
        println!(
            "300 x 300 cells, {radius} mm radius on a {resolution} mm lattice: {} polygons in {millis:.1} ms",
            ground.polygon_count(),
        );
    }
    let ground = terrain.generate(&Layer::new(2000, 500)).unwrap();
    let across = |rng: &mut Rng| Point::new(rng.below(900_000) as i32, rng.below(900_000) as i32);
    let far: Vec<(Point, Point)> = (0..4000)
        .map(|_| (across(&mut rng), across(&mut rng)))
        .collect();
    let near: Vec<(Point, Point)> = (0..4000)
        .map(|_| {
            let from = across(&mut rng);
            (from, nearby(&mut rng, from))
        })
        .collect();
    time("far routes  on generated ground", &ground, &far);
    time("near routes on generated ground", &ground, &near);

    // Movement over the 4 m squares with the 600 obstacles on them, as the
    // routes among obstacles were timed. Each call is timed alone, best of
    // three, as the routes are.
    let spots: Vec<Location> = (0..4000)
        .map(|_| {
            loop {
                if let Some(at) = mesh.nearest(anywhere(&mut rng), 0) {
                    break at;
                }
            }
        })
        .collect();
    // A line from each spot, of a length between `least` and `most`
    // millimetres, in a random direction.
    let lines = |rng: &mut Rng, least: i64, most: i64| -> Vec<(Location, Point)> {
        spots
            .iter()
            .map(|&from| {
                loop {
                    let step = |rng: &mut Rng| rng.below(2 * most as usize + 1) as i64 - most;
                    let (dx, dy) = (step(rng), step(rng));
                    let squared = dx * dx + dy * dy;
                    if squared >= least * least && squared <= most * most {
                        let to = Point::new(from.point.x + dx as i32, from.point.y + dy as i32);
                        break (from, to);
                    }
                }
            })
            .collect()
    };
    let report = |label: &str, mut micros: Vec<f64>| {
        micros.sort_by(f64::total_cmp);
        let at = |q: usize| micros[micros.len() * q / 100];
        println!(
            "{label}: median {:.2} us, 95th percentile {:.2} us",
            at(50),
            at(95)
        );
    };
    let best_of_three = |call: &dyn Fn()| {
        (0..3)
            .map(|_| {
                let began = Instant::now();
                call();
                began.elapsed().as_secs_f64() * 1e6
            })
            .fold(f64::MAX, f64::min)
    };
    let steps = lines(&mut rng, 100, 1000);
    report(
        "moves of 0.1 to 1 m, sliding along walls",
        steps
            .iter()
            .map(|&(from, to)| {
                best_of_three(&|| {
                    std::hint::black_box(mesh.move_along(from, to));
                })
            })
            .collect(),
    );
    let casts = lines(&mut rng, 1000, 20_000);
    report(
        "casts of 1 to 20 m",
        casts
            .iter()
            .map(|&(from, to)| {
                best_of_three(&|| {
                    std::hint::black_box(mesh.cast(from, to).ok());
                })
            })
            .collect(),
    );
    report(
        "walls within 8 m",
        spots
            .iter()
            .map(|&from| {
                best_of_three(&|| {
                    std::hint::black_box(mesh.walls_near(from, 8000));
                })
            })
            .collect(),
    );

    // Spots round a goal and who takes which, for groups of 50, 200 and 400
    // units: a block of units where the first stands, and a goal somewhere
    // else on the map. Each call is timed alone, best of three.
    for count in [50_usize, 200, 400] {
        let (mut round, mut share, mut both) = (Vec::new(), Vec::new(), Vec::new());
        for k in 0..200 {
            let (from, goal) = (spots[k], spots[2000 + k].point);
            let block: Vec<Point> = mesh
                .spots_round(from, from.point, count, 1200)
                .iter()
                .map(|spot| spot.point)
                .collect();
            let there: Vec<Point> = mesh
                .spots_round(from, goal, count, 1200)
                .iter()
                .map(|spot| spot.point)
                .collect();
            if block.len() < count || there.len() < count {
                continue;
            }
            let found = best_of_three(&|| {
                std::hint::black_box(mesh.spots_round(from, goal, count, 1200));
            });
            let shared = best_of_three(&|| {
                std::hint::black_box(assign(&block, &there));
            });
            round.push(found);
            share.push(shared);
            both.push(found + shared);
        }
        let asked = round.len();
        report(
            &format!("{count} units, spots round a goal ({asked} goals)"),
            round,
        );
        report(&format!("{count} units, who takes which spot"), share);
        report(&format!("{count} units, both"), both);
    }

    spots_past_standing_units();

    // A thousand units on routes between random places they can reach, for
    // 600 ticks (30 s at 20 ticks a second). Routes are found beforehand. The
    // second line has the same units on the same routes, driving.
    let limits = Kinematics::per_second(500, 5000, 5000, 10_000, 6000, 20);
    let mut movers: Vec<(Mover, Follow)> = Vec::new();
    while movers.len() < 1000 {
        let (from, to) = (spots[rng.below(spots.len())], spots[rng.below(spots.len())]);
        if let Some(path) = mesh.find_path_between(from, to) {
            let heading = Angle(rng.below(1 << 32) as u32);
            let follow = Follow::new(path).with_stagger(movers.len() as u32);
            movers.push((Mover::new(from, heading), follow));
        }
    }
    let same_movers = movers.clone();
    follow_run(
        "1000 units following routes for 600 ticks",
        &mesh,
        movers,
        limits,
    );
    follow_run(
        "1000 driving units following routes for 600 ticks",
        &mesh,
        same_movers,
        limits.driving(Angle::HALF),
    );

    // Crowds: units that steer round each other as well as follow routes, on
    // the same mesh with the same 600 obstacles. Routes are found beforehand.
    // A tick is one call of `Crowd::tick`, timed alone, with the allocations
    // it made counted from the tenth tick on, when its buffers have grown.
    let width = COLS as i32 * CELL;
    let spot_between = |rng: &mut Rng, left: i32, right: i32| -> Location {
        loop {
            let at = Point::new(
                left + rng.below((right - left) as usize) as i32,
                rng.below(ROWS * CELL as usize) as i32,
            );
            if let Some(there) = mesh.nearest(at, 0) {
                break there;
            }
        }
    };
    let route = |from: Location, to: Location| -> Option<Path> { mesh.find_path_between(from, to) };
    let fifth = width / 5;

    // (a) Two armies of 250: one starts in the left fifth and goes to the
    // right fifth, the other the reverse. That is at least 154 m, more than
    // 30 s at 5 m/s, so the run is 1200 ticks (60 s) long.
    let mut army: Vec<(Location, Option<Path>)> = Vec::new();
    for (from, to) in [
        ((0, fifth), (4 * fifth, width)),
        ((4 * fifth, width), (0, fifth)),
    ] {
        for _ in 0..250 {
            let start = spot_between(&mut rng, from.0, from.1);
            let goal = spot_between(&mut rng, to.0, to.1);
            army.push((start, route(start, goal)));
        }
    }
    // The three lines after it run the same crowd, so each draws its headings
    // from a copy of the generator as it is here, and the generator the lines
    // below read is as it would be without them.
    let mut heading_rng = Rng(rng.0);
    let mut driving_rng = Rng(rng.0);
    let mut sides_rng = Rng(rng.0);
    crowd_run(
        "(a) two armies of 250 crossing, 1200 ticks",
        &mesh,
        &army,
        1200,
        Turning::Slowing,
        Told::Nothing,
        &mut rng,
    );

    // (a) again on a mesh with a height of 0 at every vertex: the same
    // polygons, the same 600 obstacles, the same places, headings and goals,
    // with routes that are found on that mesh and so record their heights, and
    // a crowd that tells levels apart (there is only the one). The arrivals and
    // allocations are (a)'s; the time is what the heights cost.
    let flat_heights = vec![0; vertices.len()];
    let mut level = NavMesh::from_polygons_with_heights(&vertices, &flat_heights, &polygons)
        .expect("the mesh again, with heights");
    let mut edit = level.edit_obstacles();
    for shape in &shapes {
        edit.add(shape, ObstacleKind::Blocked).unwrap();
    }
    drop(edit);
    let level_army: Vec<(Location, Option<Path>)> = army
        .iter()
        .map(|(start, path)| {
            let goal = path.as_ref().and_then(|path| {
                Some(Location {
                    poly: *path.corridor.last()?,
                    point: *path.points.last()?,
                })
            });
            (
                *start,
                goal.and_then(|goal| level.find_path_between(*start, goal)),
            )
        })
        .collect();
    crowd_run(
        "(a) the same on a mesh with heights, 1200 ticks",
        &level,
        &level_army,
        1200,
        Turning::Slowing,
        Told::Nothing,
        &mut heading_rng,
    );
    drop(level);

    // (a) once more on the first mesh, with every unit driving through its
    // turns: a pivot of a half turn, so that none ever stands to turn.
    crowd_run(
        "(a) the same two armies, driving, 1200 ticks",
        &mesh,
        &army,
        1200,
        Turning::Driving { pivot: Angle::HALF },
        Told::Nothing,
        &mut driving_rng,
    );

    // (a) once more, with each army on a side of its own. The two meet while
    // both are on their way, where sides change nothing, and each comes to
    // rest where the other started and has left, so they cross as they do with
    // no sides: the arrivals, new routes and allocations are (a)'s.
    crowd_run(
        "(a) the same two armies, each on its own side, 1200 ticks",
        &mesh,
        &army,
        1200,
        Turning::Slowing,
        Told::TwoSides,
        &mut sides_rng,
    );

    // (b) 2000 units spread over the map, each going to a random place.
    let mut spread: Vec<(Location, Option<Path>)> = Vec::new();
    for _ in 0..2000 {
        let start = spot_between(&mut rng, 0, width);
        let goal = spot_between(&mut rng, 0, width);
        spread.push((start, route(start, goal)));
    }
    crowd_run(
        "(b) 2000 units with random goals, 300 ticks",
        &mesh,
        &spread,
        300,
        Turning::Slowing,
        Told::Nothing,
        &mut rng,
    );

    // (d) Ten groups of 50, each starting as a block where its first unit
    // stands and sent to a random place with one route, to spots 1.2 m apart.
    // Like the others, 1200 ticks (60 s), with a group that has a member
    // stuck or without a route sent again, up to five times.
    let mut blocks: Vec<(Vec<Location>, Location)> = Vec::new();
    while blocks.len() < 10 {
        let (from, goal) = (
            spot_between(&mut rng, 0, width),
            spot_between(&mut rng, 0, width),
        );
        let start = mesh.spots_round(from, from.point, 50, 1200);
        if start.len() == 50 && mesh.find_path_between(from, goal).is_some() {
            blocks.push((start, goal));
        }
    }
    group_run(
        "(d) ten groups of 50, 1200 ticks",
        &mesh,
        &blocks,
        1200,
        &mut rng,
    );

    // (c) 500 units standing still.
    let mut idle: Vec<(Location, Option<Path>)> = Vec::new();
    for _ in 0..500 {
        idle.push((spot_between(&mut rng, 0, width), None));
    }
    crowd_run(
        "(c) 500 units standing still, 100 ticks",
        &mesh,
        &idle,
        100,
        Turning::Slowing,
        Told::Nothing,
        &mut rng,
    );

    // (e) 60 units of two classes across a generated town, on two meshes,
    // sent as one group with a route for each layer, in a crowd with the
    // settings of `CrowdSettings::for_radius(3500)`: the order of the town
    // tests, on town 1.
    town_run(
        "(e) 60 units of two classes across a town, 5000 ticks",
        1,
        5000,
    );

    // (f) A row of 40 units that are told to stand firm, one every 3 m from
    // south to north across the middle of the map, wherever there is ground,
    // and 500 walkers that start in the left fifth, no further south or north
    // than the row goes, and are sent to the right fifth. Their routes know
    // nothing of the row. The line has a generator of its own.
    let mut row_rng = Rng(0xF1A3_57A1_D000_0001);
    let mut units: Vec<(Location, Option<Path>)> = (40_000..ROWS as i32 * CELL)
        .step_by(3000)
        .filter_map(|y| mesh.nearest(Point::new(width / 2 + CELL / 2, y), 0))
        .take(40)
        .map(|at| (at, None))
        .collect();
    assert_eq!(units.len(), 40, "the map has room for the row");
    let (south, north) = (units[0].0.point.y, units[39].0.point.y);
    let beside_the_row = |rng: &mut Rng, left: i32, right: i32| -> Location {
        loop {
            let at = Point::new(
                left + rng.below((right - left) as usize) as i32,
                south + rng.below((north - south) as usize) as i32,
            );
            if let Some(there) = mesh.nearest(at, 0) {
                break there;
            }
        }
    };
    for _ in 0..500 {
        let start = beside_the_row(&mut row_rng, 0, fifth);
        let goal = beside_the_row(&mut row_rng, 4 * fifth, width);
        units.push((start, route(start, goal)));
    }
    crowd_run(
        "(f) 500 walkers past a row of 40 units that stand firm, 1200 ticks",
        &mesh,
        &units,
        1200,
        Turning::Slowing,
        Told::Firm(40),
        &mut row_rng,
    );
}

/// Finds the spots of 25 units round a goal in the middle of 400 units that
/// stand, with `spots_round_where` and `Crowd::taken`, and prints how long it
/// took and how many places were asked about. The units that stand are a block
/// of 20 by 20 at rest, of another side, 1.5 m centre to centre, on open ground
/// of its own, and the 25 wait 60 m west of the goal. It draws no random
/// number.
fn spots_past_standing_units() {
    let side = 400_000;
    let corners = [
        Point::new(0, 0),
        Point::new(side, 0),
        Point::new(side, side),
        Point::new(0, side),
    ];
    let mesh = NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]]).unwrap();
    let goal = Point::new(side / 2, side / 2);
    let spec = AgentSpec {
        layer: 0,
        limits: Kinematics::per_second(500, 5000, 5000, 10_000, 6000, 20),
        weight: 1,
    };
    let block = (0..400).map(|k| {
        let (column, row) = (k % 20, k / 20);
        let off = |n: i32| (2 * n - 19) * 750;
        (Point::new(goal.x + off(column), goal.y + off(row)), 1)
    });
    let waiting = (0..25).map(|k| {
        let (column, row) = (k % 5, k / 5);
        let at = Point::new(goal.x - 60_000 + column * 1500, goal.y - 3000 + row * 1500);
        (at, 2)
    });
    let mut crowd = Crowd::new(CrowdSettings::default());
    for (at, of) in block.chain(waiting) {
        let there = mesh.nearest(at, 0).expect("open ground");
        let id = crowd.add(spec, there, Angle::ZERO);
        crowd.set_side(id, of);
    }
    let from = mesh
        .nearest(Point::new(goal.x - 60_000, goal.y), 0)
        .expect("open ground");
    let ((spots, asked), millis) = best_of(20, || {
        let mut asked = 0;
        let spots = mesh.spots_round_where(from, goal, 25, 1100, |place| {
            asked += 1;
            !crowd.taken(&[&mesh], 0, place, 500, 2)
        });
        (spots.len(), asked)
    });
    println!(
        "25 units, spots past 400 units that stand: {millis:.2} ms; {spots} spots, {asked} places asked"
    );
}

/// What the units of a crowd line are told, besides their routes.
#[derive(Clone, Copy)]
enum Told {
    /// Nothing.
    Nothing,
    /// The first half of the units are put on side 1, and the rest on side 2.
    TwoSides,
    /// The first units, this many of them, are told to stand firm.
    Firm(usize),
}

/// Takes each unit along its route, with no crowd, for 600 ticks and prints
/// how long a tick took and how many units arrived. A tick is the three calls
/// a game makes for each unit still on its way.
fn follow_run(label: &str, mesh: &NavMesh, mut movers: Vec<(Mover, Follow)>, limits: Kinematics) {
    let settings = FollowSettings::default();
    let mut ticks = Vec::new();
    for tick in 0..600_u64 {
        let began = Instant::now();
        for (mover, follow) in &mut movers {
            if follow.status() == Status::Moving || mover.speed > 0 {
                let want = follow.want(mover, &limits);
                mover.step(mesh, &limits, want);
                follow.update(mesh, mover, &settings, tick);
            }
        }
        ticks.push(began.elapsed().as_secs_f64() * 1e3);
    }
    let arrived = movers
        .iter()
        .filter(|(mover, follow)| follow.status() == Status::Arrived && mover.speed == 0)
        .count();
    ticks.sort_by(f64::total_cmp);
    println!(
        "{label}: median tick {:.2} ms, 95th percentile {:.2} ms, worst {:.2} ms; {arrived} arrived",
        ticks[300], ticks[570], ticks[599]
    );
}

/// Runs a crowd of units, each at a place and on a route if it has one, for
/// `ticks` ticks, and prints how long a tick took and what it allocated. Every
/// unit turns as `turning` says, and is told what `told` says. For units told
/// to stand firm it also prints the most that any of them was from its place
/// at the end of any tick.
fn crowd_run(
    label: &str,
    mesh: &NavMesh,
    units: &[(Location, Option<Path>)],
    ticks: u64,
    turning: Turning,
    told: Told,
    rng: &mut Rng,
) {
    let limits = Kinematics {
        turning,
        ..Kinematics::per_second(500, 5000, 5000, 10_000, 6000, 20)
    };
    let spec = AgentSpec {
        layer: 0,
        limits,
        weight: 1,
    };
    let mut crowd = Crowd::new(CrowdSettings::default());
    // The units told to stand firm, each with its place.
    let mut firm: Vec<(AgentId, Point)> = Vec::new();
    for (k, (at, path)) in units.iter().enumerate() {
        let heading = Angle(rng.below(1 << 32) as u32);
        let id = crowd.add(spec, *at, heading);
        match told {
            Told::Nothing => {}
            Told::TwoSides => {
                crowd.set_side(id, if k < units.len() / 2 { 1 } else { 2 });
            }
            Told::Firm(count) if k < count => {
                crowd.set_firm(id, true);
                firm.push((id, at.point));
            }
            Told::Firm(_) => {}
        }
        if let Some(path) = path {
            crowd.set_route(id, Follow::new(path.clone()));
        }
    }
    let mut furthest = 0;
    // As a game does, a unit that is stuck or has lost its route is given a
    // new one from the polygon it is on, up to five times. That is timed
    // apart from the tick.
    let mut tries = vec![0_u8; units.len()];
    let (mut new_routes, mut routing, mut worst_routing) = (0, 0.0_f64, 0.0_f64);
    let mut events = Vec::with_capacity(8192);
    // Room for every time, so that keeping them does not count as an
    // allocation of the tick.
    let mut times = Vec::with_capacity(ticks as usize);
    let mut arrived = 0;
    let (mut allocated, mut worst_allocated) = (0, 0);
    for tick in 0..ticks {
        let before = ALLOCATIONS.load(Ordering::Relaxed);
        let began = Instant::now();
        crowd.tick(&[mesh], &mut events);
        times.push(began.elapsed().as_secs_f64() * 1e3);
        let made = ALLOCATIONS.load(Ordering::Relaxed) - before;
        if tick >= 10 {
            allocated += made;
            worst_allocated = worst_allocated.max(made);
        }
        arrived += events
            .iter()
            .filter(|event| matches!(event, Event::Arrived(_)))
            .count();
        for &(id, place) in &firm {
            let at = crowd.agent(id).expect("the unit is in the crowd").at;
            furthest = furthest.max(dist(at.point, place));
        }

        let began = Instant::now();
        for event in &events {
            let id = match *event {
                Event::Stalled(id) | Event::NeedsRoute(id) => id,
                _ => continue,
            };
            let k = id.index() as usize;
            // The end of the route the unit was given, with the polygon it ends on.
            let goal = units[k].1.as_ref().and_then(|path| {
                Some(Location {
                    poly: *path.corridor.last()?,
                    point: *path.points.last()?,
                })
            });
            let Some(goal) = goal else {
                continue;
            };
            if tries[k] >= 5 {
                continue;
            }
            tries[k] += 1;
            // Plan from the unit's own place, not from its point: a point can
            // be on two polygons that do not join there, such as the two
            // across the corner where two walls meet, and `find_path` takes
            // the lower one, which may not be the one the unit is on. A route
            // from the wrong one can start with a leg the unit cannot walk.
            let here = crowd.agent(id).expect("the unit is in the crowd").at;
            if let Some(path) = mesh.find_path_between(here, goal) {
                crowd.set_route(id, Follow::new(path));
                new_routes += 1;
            }
        }
        let spent = began.elapsed().as_secs_f64() * 1e3;
        routing += spent;
        worst_routing = worst_routing.max(spent);
    }
    times.sort_by(f64::total_cmp);
    let at = |q: usize| times[(times.len() * q / 100).min(times.len() - 1)];
    println!(
        "{label}: median tick {:.2} ms, 95th percentile {:.2} ms, worst {:.2} ms; {arrived} arrived; {:.2} allocations a tick after the tenth (at most {worst_allocated})",
        at(50),
        at(95),
        times[times.len() - 1],
        allocated as f64 / (ticks - 10) as f64
    );
    if new_routes > 0 {
        println!(
            "    and {new_routes} new routes, {:.3} ms a tick on average, worst {:.2} ms",
            routing / ticks as f64,
            worst_routing
        );
    }
    if !firm.is_empty() {
        println!("    and no unit that stands firm was more than {furthest} mm from its place");
    }
}

/// Runs groups, each a block of units that starts where it is and goes to a
/// goal, for `ticks` ticks, and prints how long a tick took, what it
/// allocated and how many groups arrived.
fn group_run(
    label: &str,
    mesh: &NavMesh,
    groups: &[(Vec<Location>, Location)],
    ticks: u64,
    rng: &mut Rng,
) {
    let limits = Kinematics::per_second(500, 5000, 5000, 10_000, 6000, 20);
    let spec = AgentSpec {
        layer: 0,
        limits,
        weight: 1,
    };
    let mut crowd = Crowd::new(CrowdSettings::default());
    let mut members: Vec<Vec<AgentId>> = Vec::new();
    for (starts, _) in groups {
        let ids: Vec<AgentId> = starts
            .iter()
            .map(|&at| crowd.add(spec, at, Angle(rng.below(1 << 32) as u32)))
            .collect();
        members.push(ids);
    }
    // Sends the units `ids` to `goal`: one route from the first, spots for
    // all, and each unit the spot that `assign` gives it. Returns whether the
    // group was sent. (A member that stalls is not sent again with its group:
    // it is given a route to its own spot, below.)
    let send = |crowd: &mut Crowd, ids: &[AgentId], goal: Location| -> bool {
        let views: Vec<Location> = ids
            .iter()
            .map(|&id| crowd.agent(id).expect("the unit is in the crowd").at)
            .collect();
        let Some(path) = mesh.find_path_between(views[0], goal) else {
            return false;
        };
        let spots = mesh.spots_round(views[0], goal.point, ids.len(), 1200);
        if spots.len() < ids.len() {
            return false;
        }
        let here: Vec<Point> = views.iter().map(|at| at.point).collect();
        let there: Vec<Point> = spots.iter().map(|spot| spot.point).collect();
        let mine: Vec<Location> = assign(&here, &there).iter().map(|&k| spots[k]).collect();
        crowd.move_group(&[mesh], ids, path, &mine).is_some()
    };
    let mut sent = 0;
    for (g, (_, goal)) in groups.iter().enumerate() {
        if send(&mut crowd, &members[g], *goal) {
            sent += 1;
        }
    }
    // How many routes each unit has been given again.
    let mut tries = vec![0_u8; members.iter().map(Vec::len).sum()];
    let (mut new_routes, mut routing, mut worst_routing) = (0, 0.0_f64, 0.0_f64);
    let mut events = Vec::with_capacity(8192);
    let mut times = Vec::with_capacity(ticks as usize);
    let (mut arrived, mut groups_arrived) = (0, 0);
    let (mut allocated, mut worst_allocated) = (0, 0);
    for tick in 0..ticks {
        let before = ALLOCATIONS.load(Ordering::Relaxed);
        let began = Instant::now();
        crowd.tick(&[mesh], &mut events);
        times.push(began.elapsed().as_secs_f64() * 1e3);
        let made = ALLOCATIONS.load(Ordering::Relaxed) - before;
        if tick >= 10 {
            allocated += made;
            worst_allocated = worst_allocated.max(made);
        }
        let mut again: Vec<AgentId> = Vec::new();
        for event in &events {
            match *event {
                Event::Arrived(_) => arrived += 1,
                Event::GroupArrived(_) => groups_arrived += 1,
                Event::Stalled(id) | Event::NeedsRoute(id) => again.push(id),
                Event::Corner { .. } => {}
            }
        }

        // A member that stalls or loses its way is given a route from where
        // it is to its own spot, up to 5 times, and stays in its group.
        let began = Instant::now();
        for id in again {
            let k = id.index() as usize;
            if tries[k] >= 5 {
                continue;
            }
            let (Some(spot), Some(view)) = (crowd.spot(id), crowd.agent(id)) else {
                continue;
            };
            if let Some(path) = mesh.find_path_between(view.at, spot)
                && crowd.set_member_route(id, path)
            {
                tries[k] += 1;
                new_routes += 1;
            }
        }
        let spent = began.elapsed().as_secs_f64() * 1e3;
        routing += spent;
        worst_routing = worst_routing.max(spent);
    }
    times.sort_by(f64::total_cmp);
    let at = |q: usize| times[(times.len() * q / 100).min(times.len() - 1)];
    println!(
        "{label}: median tick {:.2} ms, 95th percentile {:.2} ms, worst {:.2} ms; {sent} groups sent, {arrived} units arrived, {groups_arrived} groups arrived; {:.2} allocations a tick after the tenth (at most {worst_allocated})",
        at(50),
        at(95),
        times[times.len() - 1],
        allocated as f64 / (ticks - 10) as f64
    );
    if new_routes > 0 {
        println!(
            "    and {new_routes} new routes for members, {:.3} ms a tick on average, worst {:.2} ms",
            routing / ticks as f64,
            worst_routing
        );
    }
}

/// Runs the order of the town tests across the town that `seed` makes, for
/// `ticks` ticks, and prints how long a tick took, what it allocated, how many
/// units arrived and how many new routes were given. As a game does, a unit
/// that reports `Stalled` or `NeedsRoute` is given a route from its own place
/// to its spot, which is timed apart from the tick.
fn town_run(label: &str, seed: u64, ticks: u64) {
    let town = town_map::Town::new(seed);
    let mut order = town_map::Order::new(&town);
    let meshes = [&town.small, &town.large];
    let units = order.units.len();
    let (mut new_routes, mut routing, mut worst_routing) = (0, 0.0_f64, 0.0_f64);
    let mut events = Vec::with_capacity(8192);
    let mut times = Vec::with_capacity(ticks as usize);
    let mut arrived = vec![false; units];
    let (mut allocated, mut worst_allocated) = (0, 0);
    for tick in 0..ticks {
        let before = ALLOCATIONS.load(Ordering::Relaxed);
        let began = Instant::now();
        order.crowd.tick(&meshes, &mut events);
        times.push(began.elapsed().as_secs_f64() * 1e3);
        let made = ALLOCATIONS.load(Ordering::Relaxed) - before;
        if tick >= 10 {
            allocated += made;
            worst_allocated = worst_allocated.max(made);
        }
        for event in &events {
            if let Event::Arrived(id) = *event {
                arrived[id.index() as usize] = true;
            }
        }

        let began = Instant::now();
        new_routes += order.reroute(&town, &events);
        let spent = began.elapsed().as_secs_f64() * 1e3;
        routing += spent;
        worst_routing = worst_routing.max(spent);
    }
    times.sort_by(f64::total_cmp);
    let at = |q: usize| times[(times.len() * q / 100).min(times.len() - 1)];
    println!(
        "{label}: median tick {:.2} ms, 95th percentile {:.2} ms, worst {:.2} ms; {} of {units} arrived; {:.2} allocations a tick after the tenth (at most {worst_allocated})",
        at(50),
        at(95),
        times[times.len() - 1],
        arrived.iter().filter(|&&yes| yes).count(),
        allocated as f64 / (ticks - 10) as f64
    );
    println!(
        "    and {new_routes} new routes, {:.3} ms a tick on average, worst {:.2} ms",
        routing / ticks as f64,
        worst_routing
    );
}
