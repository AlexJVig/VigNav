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

use std::time::Instant;

use vignav::{
    Angle, Follow, FollowSettings, Kinematics, Layer, Location, Mover, NavMesh, ObstacleKind,
    Point, Status, Terrain,
};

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

    // A thousand units on routes between random places they can reach, for
    // 600 ticks (30 s at 20 ticks a second). A tick is the three calls a game
    // makes for each unit still on its way; routes are found beforehand.
    let limits = Kinematics::per_second(500, 5000, 5000, 10_000, 6000, 20);
    let settings = FollowSettings::default();
    let mut movers: Vec<(Mover, Follow)> = Vec::new();
    while movers.len() < 1000 {
        let (from, to) = (spots[rng.below(spots.len())], spots[rng.below(spots.len())]);
        if let Some(path) = mesh.find_path_between(from, to) {
            let heading = Angle(rng.below(1 << 32) as u32);
            let follow = Follow::new(path).with_stagger(movers.len() as u32);
            movers.push((Mover::new(from, heading), follow));
        }
    }
    let mut ticks = Vec::new();
    for tick in 0..600_u64 {
        let began = Instant::now();
        for (mover, follow) in &mut movers {
            if follow.status() == Status::Moving || mover.speed > 0 {
                let want = follow.want(mover, &limits);
                mover.step(&mesh, &limits, want);
                follow.update(&mesh, mover, &settings, tick);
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
        "1000 units following routes for 600 ticks: median tick {:.2} ms, 95th percentile {:.2} ms, worst {:.2} ms; {arrived} arrived",
        ticks[300], ticks[570], ticks[599]
    );
}
