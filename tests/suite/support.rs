//! Shared fixtures: the L-shaped mesh, maps drawn as text, random maps, the
//! checks every route must pass, a driver that runs a unit along a route and
//! checks every tick, and a scenario that does the same for a crowd. Also
//! meshes with heights: a flyover, a platform, and block maps of two storeys.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

pub use vignav::geom::{COORD_LIMIT, convex_hull, cross, dist, dist_sq, grow_convex};
pub use vignav::{
    AgentId, AgentSpec, AgentView, Angle, Coord, Crowd, CrowdSettings, Event, Follow,
    FollowSettings, GenerateError, GroupId, Hit, Kinematics, Layer, Location, MeshError, Mover,
    NavMesh, ObstacleId, ObstacleKind, Path, PathError, Point, PolyId, Status, Terrain, Turning,
    Velocity, assign,
};

/// One metre.
pub const M: i32 = 1000;

pub fn p(x: i32, y: i32) -> Point {
    Point::new(x, y)
}

/// The corners of three 1 m squares in an L: A at the origin, B to its
/// right, C above B. The notch above A is off the mesh.
pub const L_VERTICES: [Point; 8] = [
    Point::new(0, 0),
    Point::new(M, 0),
    Point::new(2 * M, 0),
    Point::new(0, M),
    Point::new(M, M),
    Point::new(2 * M, M),
    Point::new(M, 2 * M),
    Point::new(2 * M, 2 * M),
];
pub const L_POLYGONS: [[u32; 4]; 3] = [[0, 1, 4, 3], [1, 2, 5, 4], [4, 5, 7, 6]];
pub const A: PolyId = PolyId(0);
pub const B: PolyId = PolyId(1);
pub const C: PolyId = PolyId(2);

pub fn l_shape() -> NavMesh {
    NavMesh::from_polygons(&L_VERTICES, &L_POLYGONS).unwrap()
}

pub fn links(mesh: &NavMesh, poly: PolyId) -> Vec<Option<PolyId>> {
    mesh.neighbors(poly).collect()
}

/// A 20 m square of open ground as a single polygon.
pub fn field() -> NavMesh {
    let corners = [p(0, 0), p(20 * M, 0), p(20 * M, 20 * M), p(0, 20 * M)];
    NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]]).unwrap()
}

/// An axis-aligned rectangle, counter-clockwise, from metres.
pub fn rect(x0: i32, y0: i32, x1: i32, y1: i32) -> [Point; 4] {
    [
        p(x0 * M, y0 * M),
        p(x1 * M, y0 * M),
        p(x1 * M, y1 * M),
        p(x0 * M, y1 * M),
    ]
}

/// Whether `q` is more than 2 mm inside a convex shape: further in than
/// rounding can account for.
pub fn deep_inside(shape: &[Point], q: Point) -> bool {
    (0..shape.len()).all(|i| {
        let (a, b) = (shape[i], shape[(i + 1) % shape.len()]);
        cross(a, b, q) as f64 > 2.0 * (dist_sq(a, b) as f64).sqrt()
    })
}

/// The points of a route every 50 mm along it.
pub fn samples(path: &Path) -> Vec<Point> {
    let mut points = Vec::new();
    for leg in path.points.windows(2) {
        let steps = (dist(leg[0], leg[1]) / 50).max(1);
        for k in 0..=steps {
            let along = |a: i32, b: i32| a + (i64::from(b - a) * k / steps) as i32;
            points.push(p(along(leg[0].x, leg[1].x), along(leg[0].y, leg[1].y)));
        }
    }
    points
}

/// A small fixed-seed generator, so the random maps are the same every run.
pub struct Rng(pub u64);

impl Rng {
    pub fn below(&mut self, n: usize) -> usize {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        ((self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 33) % n as u64) as usize
    }
}

/// A grid of 1 m cells, some of them blocked. Cell 0 is the bottom-left
/// one and cells count along each row, then up.
pub struct Map {
    pub width: usize,
    pub height: usize,
    pub blocked: Vec<bool>,
    /// Where the bottom-left corner of the map sits.
    pub origin: Point,
    /// The lettered cells of a drawn map.
    marks: Vec<(char, usize)>,
}

impl Map {
    /// A map with nothing blocked.
    pub fn open(width: usize, height: usize) -> Self {
        Self::drawn(
            &vec![".".repeat(width); height]
                .iter()
                .map(String::as_str)
                .collect::<Vec<_>>(),
        )
    }

    /// A map drawn as text, top row first: `#` is blocked, `.` is free, and
    /// a letter is a free cell that [`Map::at`] can find again.
    ///
    /// ```text
    /// S.#..
    /// ..#..
    /// ....G
    /// ```
    pub fn drawn(rows: &[&str]) -> Self {
        let (width, height) = (rows[0].len(), rows.len());
        let mut map = Self {
            width,
            height,
            blocked: vec![false; width * height],
            origin: p(0, 0),
            marks: Vec::new(),
        };
        for (row, line) in rows.iter().enumerate() {
            assert_eq!(
                line.len(),
                width,
                "every row of a drawn map is the same width"
            );
            for (x, symbol) in line.chars().enumerate() {
                let cell = (height - 1 - row) * width + x;
                match symbol {
                    '#' => map.blocked[cell] = true,
                    '.' => {}
                    mark => map.marks.push((mark, cell)),
                }
            }
        }
        map
    }

    pub fn random(rng: &mut Rng, width: usize, height: usize, blocked_percent: usize) -> Self {
        let mut map = Self::open(width, height);
        for cell in 0..width * height {
            map.blocked[cell] = rng.below(100) < blocked_percent;
        }
        map
    }

    /// The same map moved so that its bottom-left corner is at `origin`.
    pub fn moved_to(mut self, origin: Point) -> Self {
        self.origin = origin;
        self
    }

    /// Every lettered cell of a drawn map, as the letter and the cell.
    pub fn marks(&self) -> &[(char, usize)] {
        &self.marks
    }

    /// The cell a letter was drawn in.
    pub fn cell(&self, mark: char) -> usize {
        let found = self.marks.iter().find(|&&(m, _)| m == mark);
        found
            .unwrap_or_else(|| panic!("the map has no cell marked {mark}"))
            .1
    }

    /// The centre of the cell a letter was drawn in.
    pub fn at(&self, mark: char) -> Point {
        self.centre(self.cell(mark))
    }

    /// The corner of the cell grid `x` cells right of and `y` cells above
    /// the bottom-left corner of the map.
    pub fn corner(&self, x: i32, y: i32) -> Point {
        p(self.origin.x + x * M, self.origin.y + y * M)
    }

    pub fn centre(&self, cell: usize) -> Point {
        p(
            self.origin.x + (cell % self.width) as i32 * M + 500,
            self.origin.y + (cell / self.width) as i32 * M + 500,
        )
    }

    /// The same map as terrain to generate a mesh from.
    pub fn terrain(&self) -> Terrain {
        let mut terrain = Terrain::new(self.origin, M, self.width, self.height).unwrap();
        for cell in (0..self.blocked.len()).filter(|&cell| self.blocked[cell]) {
            terrain.set_blocked(cell % self.width, cell / self.width, true);
        }
        terrain
    }

    /// The four corners of a cell, counter-clockwise.
    pub fn cell_corners(&self, cell: usize) -> [Point; 4] {
        let (x, y) = ((cell % self.width) as i32, (cell / self.width) as i32);
        [
            self.corner(x, y),
            self.corner(x + 1, y),
            self.corner(x + 1, y + 1),
            self.corner(x, y + 1),
        ]
    }

    /// The same ground built the other way: a mesh of the whole map with an
    /// obstacle laid over every blocked cell.
    pub fn mesh_with_obstacles(&self) -> NavMesh {
        let mut mesh = Map::open(self.width, self.height)
            .moved_to(self.origin)
            .navmesh();
        let mut edit = mesh.edit_obstacles();
        for cell in (0..self.blocked.len()).filter(|&cell| self.blocked[cell]) {
            edit.add(&self.cell_corners(cell), ObstacleKind::Blocked)
                .unwrap();
        }
        drop(edit);
        mesh
    }

    /// The mesh alone, for tests that do not need to know which polygon a
    /// cell landed in.
    pub fn navmesh(&self) -> NavMesh {
        self.mesh().0
    }

    /// Builds the mesh by linking shared edges. Also returns the polygon of
    /// each cell.
    pub fn mesh(&self) -> (NavMesh, Vec<Option<PolyId>>) {
        let (vertices, polygons, cell_poly) = self.polygons();
        (
            NavMesh::from_polygons(&vertices, &polygons).unwrap(),
            cell_poly,
        )
    }

    /// One polygon per horizontal run of free cells, with a corner at every
    /// cell boundary so that runs in neighbouring rows share whole edges.
    /// Returns the vertices, the polygons and the polygon of each cell.
    pub fn polygons(&self) -> (Vec<Point>, Vec<Vec<u32>>, Vec<Option<PolyId>>) {
        let vertex = |x: usize, y: usize| (y * (self.width + 1) + x) as u32;
        let vertices: Vec<Point> = (0..(self.width + 1) * (self.height + 1))
            .map(|i| self.corner((i % (self.width + 1)) as i32, (i / (self.width + 1)) as i32))
            .collect();
        let mut polygons: Vec<Vec<u32>> = Vec::new();
        let mut cell_poly = vec![None; self.width * self.height];
        for y in 0..self.height {
            let mut x = 0;
            while x < self.width {
                let from = x;
                while x < self.width && !self.blocked[y * self.width + x] {
                    cell_poly[y * self.width + x] = Some(PolyId(polygons.len() as u32));
                    x += 1;
                }
                if x > from {
                    let bottom = (from..=x).map(|gx| vertex(gx, y));
                    let top = (from..=x).rev().map(|gx| vertex(gx, y + 1));
                    polygons.push(bottom.chain(top).collect());
                } else {
                    x += 1;
                }
            }
        }
        (vertices, polygons, cell_poly)
    }

    /// Labels each free cell with its 4-connected region.
    pub fn regions(&self) -> Vec<usize> {
        let mut region = vec![usize::MAX; self.blocked.len()];
        for seed in 0..self.blocked.len() {
            if self.blocked[seed] || region[seed] != usize::MAX {
                continue;
            }
            region[seed] = seed;
            let mut pending = vec![seed];
            while let Some(cell) = pending.pop() {
                let (x, y) = (cell % self.width, cell / self.width);
                let around = [
                    (x > 0).then(|| cell - 1),
                    (x + 1 < self.width).then(|| cell + 1),
                    (y > 0).then(|| cell - self.width),
                    (y + 1 < self.height).then(|| cell + self.width),
                ];
                for next in around.into_iter().flatten() {
                    if !self.blocked[next] && region[next] == usize::MAX {
                        region[next] = seed;
                        pending.push(next);
                    }
                }
            }
        }
        region
    }

    /// Length of the shortest route between two cell centres that moves
    /// from centre to centre among the eight neighbours, cutting a corner
    /// only where both cells beside the diagonal are free. It is a real
    /// route, so the shortest route of all is no longer than this.
    pub fn octile(&self, from: usize, to: usize) -> i64 {
        let (width, height) = (self.width as i64, self.height as i64);
        let free = |x: i64, y: i64| {
            (0..width).contains(&x)
                && (0..height).contains(&y)
                && !self.blocked[(y * width + x) as usize]
        };
        let mut best = vec![i64::MAX; self.blocked.len()];
        let mut open = BinaryHeap::from([Reverse((0, from))]);
        best[from] = 0;
        while let Some(Reverse((cost, cell))) = open.pop() {
            if cell == to {
                return cost;
            }
            let (x, y) = (cell as i64 % width, cell as i64 / width);
            for (dx, dy) in [
                (-1, -1),
                (0, -1),
                (1, -1),
                (-1, 0),
                (1, 0),
                (-1, 1),
                (0, 1),
                (1, 1),
            ] {
                if !(free(x + dx, y + dy) && free(x + dx, y) && free(x, y + dy)) {
                    continue;
                }
                let next = ((y + dy) * width + x + dx) as usize;
                // A diagonal is 1414.2 mm; round it up to stay an upper bound.
                let reached = cost + if dx != 0 && dy != 0 { 1415 } else { 1000 };
                if reached < best[next] {
                    best[next] = reached;
                    open.push(Reverse((reached, next)));
                }
            }
        }
        panic!("cell {to} cannot be reached from cell {from}");
    }
}

/// Checks everything a route must satisfy on a mesh with no obstacles: all
/// of [`check_route`], and that every turn is at a corner of a polygon the
/// route crosses.
pub fn check_path(mesh: &NavMesh, path: &Path, start: Point, goal: Point) {
    check_route(mesh, path, start, goal);
    let turns = path.points.len().saturating_sub(2);
    for turn in path.points.iter().skip(1).take(turns) {
        let at_a_corner = |&poly: &PolyId| mesh.corners(poly).any(|corner| corner == *turn);
        assert!(
            path.corridor.iter().any(at_a_corner),
            "turn at {turn:?} is not a corner"
        );
    }
}

/// Checks everything a route must satisfy whatever is on the mesh.
pub fn check_route(mesh: &NavMesh, path: &Path, start: Point, goal: Point) {
    assert_eq!(path.points.first(), Some(&start));
    assert_eq!(path.points.last(), Some(&goal));
    assert!(path.points.windows(2).all(|leg| leg[0] != leg[1]));
    assert!(mesh.contains(path.corridor[0], start));
    assert!(mesh.contains(path.corridor[path.corridor.len() - 1], goal));
    for step in path.corridor.windows(2) {
        assert!(
            mesh.neighbors(step[0]).any(|n| n == Some(step[1])),
            "corridor breaks at {step:?}"
        );
    }
    // The route stays on the mesh. Samples are rounded to the millimetre,
    // so allow them that much.
    for leg in path.points.windows(2) {
        let steps = (dist(leg[0], leg[1]) / 50).max(1);
        for k in 0..=steps {
            let along = |a: i32, b: i32| a + (i64::from(b - a) * k / steps) as i32;
            let sample = p(along(leg[0].x, leg[1].x), along(leg[0].y, leg[1].y));
            assert!(
                mesh.nearest(sample, 2).is_some(),
                "route leaves the mesh at {sample:?}"
            );
        }
    }
    // Nothing beats the straight line. Each leg is rounded down, hence the
    // allowance of a millimetre per point.
    assert!(path.length() + path.points.len() as i64 >= dist(start, goal));
}

/// A random map of 1 m cells with obstacles laid over it, as the
/// fingerprints use: diamonds of 0.2 m to 2 m a side, every fourth of them
/// ground to avoid when `avoided` is set, and blocked otherwise.
pub struct Scattered {
    pub map: Map,
    pub mesh: NavMesh,
    pub rng: Rng,
}

/// The random map for `seed`, moved so that its corner is at `origin`. What
/// it holds does not depend on where that is.
pub fn scattered(seed: u64, origin: Point, avoided: bool) -> Scattered {
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
    let map = Map::random(&mut rng, 24, 16, 22).moved_to(origin);
    let mut mesh = map.navmesh();
    let mut edit = mesh.edit_obstacles();
    for k in 0..16_u32 {
        let (x, y) = (
            origin.x + rng.below(24_000) as i32,
            origin.y + rng.below(16_000) as i32,
        );
        let reach = |rng: &mut Rng| 200 + rng.below(1800) as i32;
        let shape = [
            p(x - reach(&mut rng), y),
            p(x, y - reach(&mut rng)),
            p(x + reach(&mut rng), y),
            p(x, y + reach(&mut rng)),
        ];
        let kind = if avoided && k.is_multiple_of(4) {
            ObstacleKind::Avoid
        } else {
            ObstacleKind::Blocked
        };
        edit.add(&shape, kind).unwrap();
    }
    drop(edit);
    Scattered { map, mesh, rng }
}

impl Scattered {
    /// A random place on the ground, to the millimetre.
    pub fn spot(&mut self) -> Location {
        loop {
            let q = p(
                self.map.origin.x + self.rng.below(24_000) as i32,
                self.map.origin.y + self.rng.below(16_000) as i32,
            );
            if let Some(at) = self.mesh.nearest(q, 0) {
                return at;
            }
        }
    }
}

/// Limits for a unit of a typical size at 20 ticks a second: 5 m/s, gaining
/// 5 m/s each second, losing 10, turning 6 rad/s.
pub fn typical_limits() -> Kinematics {
    Kinematics::per_second(500, 5_000, 5_000, 10_000, 6_000, 20)
}

/// Name and kinematics of the three kinds of unit that the tests of turning
/// use, at 20 ticks a second. All three are in the suite already: "small" is
/// [`typical_limits`], which the random maps use (`random`), and the two others
/// are the kinds of the town order (`town_map`). At top speed their turning
/// radius (the speed over the turn rate) is 0.83 m, 1.35 m and 4.95 m, and a
/// half turn takes 11, 10 and 35 ticks.
pub fn turning_kinds() -> [(&'static str, Kinematics); 3] {
    [
        ("small", typical_limits()),
        (
            "town-small",
            Kinematics::per_second(2000, 9000, 4500, 9000, 6670, 20),
        ),
        (
            "town-large",
            Kinematics::per_second(3500, 9000, 4500, 9000, 1820, 20),
        ),
    ]
}

/// Name and angle of the three pivots that the tests of turning use: 15
/// degrees, a quarter turn and a half turn.
pub fn pivots() -> [(&'static str, Angle); 3] {
    [
        ("drive15", Angle(178_956_970)),
        ("drive90", Angle::QUARTER),
        ("drive180", Angle::HALF),
    ]
}

/// A place on the ground.
pub fn standing(mesh: &NavMesh, point: Point) -> Location {
    mesh.nearest(point, 0)
        .unwrap_or_else(|| panic!("{point:?} is not on the ground"))
}

/// What a driven unit was doing at the end of one tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    pub at: Location,
    /// The true position, in micrometres.
    pub exact: (i64, i64),
    pub speed: u32,
    pub heading: Angle,
    pub status: Status,
    pub next: usize,
}

/// One unit following a route, a tick at a time. Every tick it checks what
/// must hold of any unit on any ground:
///
/// - it is on the ground, to within the 2 mm rounding allows, so never
///   inside blocked ground;
/// - its speed is at most the top speed, and changed by at most `accel` up or
///   `brake` down;
/// - its heading changed by at most `turn`;
/// - it moved at most its speed, and 2 mm for rounding;
/// - it reports how far it moved, and the route never goes back to a corner.
pub struct Drive<'a> {
    pub mesh: &'a NavMesh,
    pub mover: Mover,
    pub follow: Follow,
    pub limits: Kinematics,
    pub settings: FollowSettings,
    pub tick: u64,
    pub trace: Vec<Sample>,
}

/// A [`Drive`] without its mesh: see [`Drive::into_parts`].
pub struct DriveParts {
    pub mover: Mover,
    pub follow: Follow,
    pub limits: Kinematics,
    pub settings: FollowSettings,
    pub tick: u64,
    pub trace: Vec<Sample>,
}

impl<'a> Drive<'a> {
    pub fn new(
        mesh: &'a NavMesh,
        at: Location,
        heading: Angle,
        follow: Follow,
        limits: Kinematics,
    ) -> Self {
        Self {
            mesh,
            mover: Mover::new(at, heading),
            follow,
            limits,
            settings: FollowSettings::default(),
            tick: 0,
            trace: Vec::new(),
        }
    }

    /// A unit that follows `path` from its start.
    pub fn along(mesh: &'a NavMesh, path: Path, heading: Angle, limits: Kinematics) -> Self {
        let at = standing(mesh, path.points[0]);
        Self::new(mesh, at, heading, Follow::new(path), limits)
    }

    /// One tick: the route says what it wants, the unit steps, the route
    /// looks where it got to. Returns the new status if it changed.
    pub fn tick(&mut self) -> Option<Status> {
        let (limits, mesh) = (self.limits, self.mesh);
        let (was, speed, heading, next) = (
            self.mover.exact(),
            self.mover.speed,
            self.mover.heading,
            self.follow.next_index(),
        );
        let want = self.follow.want(&self.mover, &limits);
        let moved = self.mover.step(mesh, &limits, want);
        let status = self
            .follow
            .update(mesh, &self.mover, &self.settings, self.tick);
        let (tick, now) = (self.tick, &self.mover);
        let exact = now.exact();

        assert!(
            mesh.nearest(now.at.point, 2).is_some(),
            "tick {tick}: left the ground at {:?}",
            now.at.point
        );
        assert!(
            now.speed <= limits.top_speed,
            "tick {tick}: speed {} is over the top speed",
            now.speed
        );
        assert!(
            now.speed <= speed.saturating_add(limits.accel)
                && now.speed.saturating_add(limits.brake) >= speed,
            "tick {tick}: speed went from {speed} to {}",
            now.speed
        );
        assert!(
            heading.between(now.heading).unsigned_abs() <= u64::from(limits.turn.0),
            "tick {tick}: heading went from {heading:?} to {:?}",
            now.heading
        );
        let (dx, dy) = (exact.0 - was.0, exact.1 - was.1);
        let reach = i128::from(now.speed) + 2000;
        assert!(
            i128::from(dx) * i128::from(dx) + i128::from(dy) * i128::from(dy) <= reach * reach,
            "tick {tick}: moved ({dx}, {dy}) um at speed {}",
            now.speed
        );
        assert_eq!(
            (i64::from(moved.x), i64::from(moved.y)),
            (dx, dy),
            "tick {tick}: the reported velocity is not the move"
        );
        assert_eq!(moved, now.velocity);
        assert!(
            self.follow.next_index() >= next,
            "tick {tick}: the route went back to a corner"
        );

        self.trace.push(Sample {
            at: now.at,
            exact,
            speed: now.speed,
            heading: now.heading,
            status: self.follow.status(),
            next: self.follow.next_index(),
        });
        self.tick += 1;
        status
    }

    /// What a drive holds besides the mesh, so that a test can change the mesh
    /// between ticks, which a borrow of it would not let it.
    pub fn into_parts(self) -> DriveParts {
        DriveParts {
            mover: self.mover,
            follow: self.follow,
            limits: self.limits,
            settings: self.settings,
            tick: self.tick,
            trace: self.trace,
        }
    }

    /// A drive that goes on from `parts` on `mesh`.
    pub fn from_parts(mesh: &'a NavMesh, parts: DriveParts) -> Self {
        Self {
            mesh,
            mover: parts.mover,
            follow: parts.follow,
            limits: parts.limits,
            settings: parts.settings,
            tick: parts.tick,
            trace: parts.trace,
        }
    }

    /// Ticks until the route is no longer moving and the unit has come to
    /// rest, or `most` ticks have passed.
    pub fn run(&mut self, most: u32) {
        for _ in 0..most {
            self.tick();
            if self.follow.status() != Status::Moving && self.mover.speed == 0 {
                break;
            }
        }
    }
}

// ------------------------------------------------------------ threads

/// What `run` gives for each of `cases`, each on a thread of its own, in the
/// order of `cases` whichever thread ends first.
pub fn on_threads<C: Send, R: Send>(
    cases: impl IntoIterator<Item = C>,
    run: impl Fn(C) -> R + Sync,
) -> Vec<R> {
    std::thread::scope(|scope| {
        let run = &run;
        let threads: Vec<_> = cases
            .into_iter()
            .map(|case| scope.spawn(move || run(case)))
            .collect();
        threads
            .into_iter()
            .map(|thread| {
                thread
                    .join()
                    .unwrap_or_else(|why| std::panic::resume_unwind(why))
            })
            .collect()
    })
}

// ------------------------------------------------------------ rest

/// Whether units come to rest: where each was at the last tick watched, and
/// the last tick in which each changed place, by as much as a millimetre.
pub struct Watch {
    places: Vec<Point>,
    moved: Vec<u32>,
    ticks: u32,
}

impl Watch {
    /// Watches units that are at `places` now.
    pub fn new(places: Vec<Point>) -> Self {
        Self {
            moved: vec![0; places.len()],
            places,
            ticks: 0,
        }
    }

    /// Takes where the units are, in the same order, a tick later.
    pub fn tick(&mut self, places: Vec<Point>) {
        self.ticks += 1;
        for (k, (was, now)) in self.places.iter().zip(&places).enumerate() {
            if was != now {
                self.moved[k] = self.ticks;
            }
        }
        self.places = places;
    }

    /// The units, by place, that changed place in any of the last `last`
    /// ticks watched.
    pub fn moving(&self, last: u32) -> Vec<usize> {
        let since = self.ticks.saturating_sub(last);
        (0..self.moved.len())
            .filter(|&k| self.moved[k] > since)
            .collect()
    }
}

// ------------------------------------------------------------ crowds

/// What one unit of a crowd was doing at the end of a tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Seen {
    pub at: Location,
    /// The position in micrometres, from the whole millimetres of `at`: a
    /// crowd gives no more than that.
    pub exact: (i64, i64),
    pub velocity: Velocity,
    pub heading: Angle,
    pub speed: u32,
    pub status: Option<Status>,
}

/// One unit of a scenario: where it starts and where it is sent.
#[derive(Clone, Copy, Debug)]
pub struct Unit {
    pub id: AgentId,
    /// The lowercase letter it was drawn as, or `?` for a unit not drawn.
    pub letter: char,
    pub start: Point,
    /// Where it was ordered to go, if anywhere.
    pub goal: Option<Point>,
    pub limits: Kinematics,
}

/// What a scenario needs to know that a drawn map does not say.
#[derive(Clone)]
pub struct Config {
    /// The radius of every unit, and of the ground the mesh is shrunk by.
    pub radius: Coord,
    /// The lattice, in millimetres, the mesh is drawn on.
    pub resolution: Coord,
    /// The weight of units by letter. Any unit not listed weighs 1.
    pub weights: Vec<(char, u16)>,
    /// Letters of units that are given no route and stand where they start.
    pub standing: Vec<char>,
    /// What every unit can do. The default is [`typical_limits`] of the
    /// radius.
    pub limits: Option<Kinematics>,
    /// The top speed, in micrometres a tick, of units by letter, in place of
    /// that of `limits`. Any unit not listed has the top speed of `limits`.
    pub top_speeds: Vec<(char, u32)>,
    pub settings: CrowdSettings,
    /// Obstacles laid on the mesh before any route is planned.
    pub obstacles: Vec<(Vec<Point>, ObstacleKind)>,
    /// The order, by letter, that routes are given to the crowd. Units not
    /// listed come after, in letter order.
    pub route_order: Vec<char>,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            radius: 500,
            resolution: 250,
            weights: Vec::new(),
            standing: Vec::new(),
            limits: None,
            top_speeds: Vec::new(),
            settings: CrowdSettings::default(),
            obstacles: Vec::new(),
            route_order: Vec::new(),
        }
    }
}

/// A crowd on a map, run a tick at a time. A map is drawn as text with a
/// lowercase letter for where a unit starts and the same letter in capitals
/// for where it is sent; a unit with no capital stands where it is. Every
/// tick of every run it checks, for every unit:
///
/// - it is on the ground, to within the 2 mm rounding allows, so never in
///   blocked ground;
/// - its speed is at most the top speed, and changed by at most `accel` up or
///   `brake` down;
/// - its heading changed by at most `turn`;
/// - its own step was no longer than its speed and 2 mm, and what else moved
///   it, the push of the units it overlapped, was no more than those units
///   allow;
/// - events come in ascending id order, with the events of groups after
///   those of units, and a route is arrived at once;
/// - a unit in a group goes no faster than the slowest member's top speed.
///
/// A failed check, or a failed [`Scenario::require`], panics with a picture
/// of the map at that tick.
pub struct Scenario {
    pub map: Map,
    pub mesh: NavMesh,
    pub crowd: Crowd,
    pub units: Vec<Unit>,
    pub settings: CrowdSettings,
    /// The number of ticks run.
    pub tick: u64,
    /// What each unit was doing after each tick: `trace[tick][unit]`.
    pub trace: Vec<Vec<Seen>>,
    /// Every event, with the tick it came in.
    pub events: Vec<(u64, Event)>,
    /// What each unit was doing before the first tick.
    pub before: Vec<Seen>,
    /// Every group sent with [`Scenario::send_group`], in the order sent.
    pub groups: Vec<Sent>,
    /// How many routes each unit was given, and how many times it arrived.
    routes: Vec<u32>,
    arrivals: Vec<u32>,
}

/// A group sent by [`Scenario::send_group`].
#[derive(Clone, Debug)]
pub struct Sent {
    pub id: GroupId,
    /// The members, by place, in the order they were given.
    pub members: Vec<usize>,
    /// The spot each member was given, in the same order.
    pub spots: Vec<Point>,
}

impl Scenario {
    /// A scenario from a drawn map, with the defaults of [`Config`].
    pub fn drawn(rows: &[&str]) -> Self {
        Self::configured(rows, Config::default())
    }

    /// A scenario from a drawn map. The mesh is generated for units of the
    /// configured radius.
    pub fn configured(rows: &[&str], config: Config) -> Self {
        let map = Map::drawn(rows);
        let mesh = map
            .terrain()
            .generate(&Layer::new(config.radius, config.resolution))
            .unwrap();
        let mut letters: Vec<char> = map
            .marks()
            .iter()
            .map(|&(mark, _)| mark)
            .filter(char::is_ascii_lowercase)
            .collect();
        letters.sort_unstable();
        let plans = letters
            .iter()
            .map(|&letter| Plan {
                letter,
                start: map.at(letter),
                goal: map
                    .marks()
                    .iter()
                    .any(|&(mark, _)| mark == letter.to_ascii_uppercase())
                    .then(|| map.at(letter.to_ascii_uppercase()))
                    .filter(|_| !config.standing.contains(&letter)),
                weight: config
                    .weights
                    .iter()
                    .find(|&&(l, _)| l == letter)
                    .map_or(1, |&(_, weight)| weight),
            })
            .collect();
        Self::new(map, mesh, plans, config)
    }

    /// A scenario on open ground `width` by `height` metres, with units
    /// drawn where `marks` say: a letter and the metre it is in, counted from
    /// the left and from the bottom. A lowercase letter is a start and the
    /// same letter in capitals its goal.
    pub fn on_open_ground(
        width: usize,
        height: usize,
        marks: &[(char, usize, usize)],
        config: Config,
    ) -> Self {
        let mut rows = vec![vec![b'.'; width]; height];
        for &(letter, x, y) in marks {
            rows[height - 1 - y][x] = letter as u8;
        }
        let rows: Vec<String> = rows
            .into_iter()
            .map(|row| String::from_utf8(row).unwrap())
            .collect();
        let rows: Vec<&str> = rows.iter().map(String::as_str).collect();
        Self::configured(&rows, config)
    }

    /// A scenario on a map and mesh already made. Obstacles in the
    /// configuration are laid on the mesh first. A plan with a goal is
    /// routed with `find_path_toward`; one that cannot be routed stands.
    pub fn new(map: Map, mut mesh: NavMesh, mut plans: Vec<Plan>, config: Config) -> Self {
        {
            let mut edit = mesh.edit_obstacles();
            for (shape, kind) in &config.obstacles {
                edit.add(shape, *kind).unwrap();
            }
        }
        let kinds = config.limits.unwrap_or_else(|| {
            let mut limits = typical_limits();
            limits.radius = config.radius;
            limits
        });
        let mut crowd = Crowd::new(config.settings);
        let mut units = Vec::new();
        let mut before = Vec::new();
        let mut routes = Vec::new();
        for plan in &plans {
            let mut limits = kinds;
            if let Some(&(_, top)) = config.top_speeds.iter().find(|&&(l, _)| l == plan.letter) {
                limits.top_speed = top;
            }
            let at = standing(&mesh, plan.start);
            let heading = plan
                .goal
                .and_then(|goal| {
                    Angle::of(
                        i64::from(goal.x) - i64::from(at.point.x),
                        i64::from(goal.y) - i64::from(at.point.y),
                    )
                })
                .unwrap_or(Angle::ZERO);
            let id = crowd.add(
                AgentSpec {
                    layer: 0,
                    limits,
                    weight: plan.weight,
                },
                at,
                heading,
            );
            units.push(Unit {
                id,
                letter: plan.letter,
                start: at.point,
                goal: plan.goal,
                limits,
            });
            let view = crowd.agent(id).unwrap();
            before.push(seen(&view, crowd_exact(&crowd, id)));
            routes.push(0);
        }
        // Routes, in the order asked for and then by letter.
        let mut order: Vec<usize> = (0..plans.len()).collect();
        order.sort_by_key(|&i| {
            let letter = plans[i].letter;
            (
                config
                    .route_order
                    .iter()
                    .position(|&l| l == letter)
                    .unwrap_or(usize::MAX),
                letter,
            )
        });
        plans.sort_by_key(|plan| plan.letter);
        let mut scenario = Self {
            map,
            mesh,
            crowd,
            units,
            settings: config.settings,
            tick: 0,
            trace: Vec::new(),
            events: Vec::new(),
            arrivals: vec![0; routes.len()],
            groups: Vec::new(),
            routes,
            before,
        };
        for i in order {
            scenario.send(i);
        }
        scenario
    }

    /// Plans a route for unit `unit` (by place, not id) to its goal with
    /// `find_path_toward`, and gives it to the crowd. Returns whether there
    /// was a route to give.
    pub fn send(&mut self, unit: usize) -> bool {
        let unit_data = self.units[unit];
        let Some(goal) = unit_data.goal else {
            return false;
        };
        let here = self.crowd.agent(unit_data.id).unwrap().at.point;
        let Ok(path) = self.mesh.find_path_toward(here, goal, 3000) else {
            return false;
        };
        self.give(unit, path)
    }

    /// Gives unit `unit` (by place), which is in a group, a new route to its
    /// spot, and keeps it in the group.
    pub fn give_member(&mut self, unit: usize, path: Path) -> bool {
        self.routes[unit] += 1;
        self.crowd.set_member_route(self.units[unit].id, path)
    }

    /// Gives unit `unit` (by place) a route.
    pub fn give(&mut self, unit: usize, path: Path) -> bool {
        self.routes[unit] += 1;
        self.crowd.set_route(self.units[unit].id, Follow::new(path))
    }

    /// Sends the units `members` (by place) as one group to `goal`: see
    /// [`send_group_to`]. Returns the group, or `None` if it was not sent.
    pub fn send_group(
        &mut self,
        members: &[usize],
        goal: Point,
        spacing: Coord,
    ) -> Option<GroupId> {
        let ids: Vec<AgentId> = members.iter().map(|&m| self.units[m].id).collect();
        let (id, spots) = send_group_to(&self.mesh, &mut self.crowd, &ids, goal, spacing)?;
        for &member in members {
            self.routes[member] += 1;
        }
        self.groups.push(Sent {
            id,
            members: members.to_vec(),
            spots,
        });
        Some(id)
    }

    /// The most speed unit `id` may have: its own top speed, or the slowest
    /// top speed in its group.
    pub fn top_speed(&self, id: AgentId) -> u32 {
        let own = |id: AgentId| {
            let unit = self.units.iter().find(|unit| unit.id == id).unwrap();
            unit.limits.top_speed
        };
        match self.crowd.group_of(id) {
            Some(group) => {
                let members = self.crowd.members(group).unwrap();
                members.iter().map(|&member| own(member)).min().unwrap()
            }
            None => own(id),
        }
    }

    /// The place of the unit drawn as `letter`.
    pub fn unit(&self, letter: char) -> usize {
        self.units
            .iter()
            .position(|unit| unit.letter == letter)
            .unwrap_or_else(|| panic!("no unit was drawn as {letter}"))
    }

    /// Runs `ticks` ticks.
    pub fn run(&mut self, ticks: u64) {
        for _ in 0..ticks {
            self.step();
        }
    }

    /// Runs until `done` is true of the scenario after a tick, for at most
    /// `most` ticks. Returns whether it was.
    pub fn run_until(&mut self, most: u64, done: impl Fn(&Self) -> bool) -> bool {
        for _ in 0..most {
            self.step();
            if done(self) {
                return true;
            }
        }
        false
    }

    /// One tick, with every check.
    pub fn step(&mut self) {
        let before: Vec<Seen> = self.trace.last().unwrap_or(&self.before).clone();
        // The most speed each unit may have this tick.
        let tops: Vec<u32> = self
            .units
            .iter()
            .map(|unit| self.top_speed(unit.id))
            .collect();
        let mut events = Vec::new();
        self.crowd.tick(&[&self.mesh], &mut events);
        let after: Vec<Seen> = self
            .units
            .iter()
            .map(|unit| {
                seen(
                    &self.crowd.agent(unit.id).unwrap(),
                    crowd_exact(&self.crowd, unit.id),
                )
            })
            .collect();
        self.trace.push(after.clone());
        for &event in &events {
            self.events.push((self.tick, event));
        }

        for (i, unit) in self.units.iter().enumerate() {
            let (was, now, limits) = (&before[i], &after[i], &unit.limits);
            let name = unit.letter;
            let tick = self.tick;
            let fail =
                |why: String| -> ! { self.fail(&format!("unit {name}, tick {tick}: {why}")) };
            if self.mesh.nearest(now.at.point, 2).is_none() {
                fail(format!("left the ground at {:?}", now.at.point));
            }
            if self.blocked_at(now.at.point) {
                fail(format!("is in blocked ground at {:?}", now.at.point));
            }
            if now.speed > tops[i] {
                fail(format!(
                    "speed {} is over the top speed {}",
                    now.speed, tops[i]
                ));
            }
            if now.speed > was.speed.saturating_add(limits.accel)
                || now.speed.saturating_add(limits.brake) < was.speed
            {
                fail(format!("speed went from {} to {}", was.speed, now.speed));
            }
            if was.heading.between(now.heading).unsigned_abs() > u64::from(limits.turn.0) {
                fail(format!(
                    "heading went from {:?} to {:?}",
                    was.heading, now.heading
                ));
            }
            // Its own step, then the pushes.
            let v = now.velocity;
            let step = i128::from(v.x) * i128::from(v.x) + i128::from(v.y) * i128::from(v.y);
            let reach = i128::from(now.speed) + 2000;
            if step > reach * reach {
                fail(format!("stepped {v:?} at speed {}", now.speed));
            }
            let moved = (now.exact.0 - was.exact.0, now.exact.1 - was.exact.1);
            let push = (moved.0 - i64::from(v.x), moved.1 - i64::from(v.y));
            let pushed =
                i128::from(push.0) * i128::from(push.0) + i128::from(push.1) * i128::from(push.1);
            // The places here are whole millimetres, so a push also holds the
            // change of the part below a millimetre. A slide along a wall
            // leaves up to 999 um of it on each axis, either way, so a tick
            // can change it by 2 × 999 × √2 = 2826 um with no unit near.
            let allowed = i128::from(self.push_allowed(i, &before)) + 3000;
            if pushed > allowed * allowed {
                fail(format!(
                    "was pushed {push:?} um, which units near it allow {allowed}"
                ));
            }
        }

        // Events: those of units in ascending id order, then those of groups
        // in ascending id order, and one arrival for each route.
        let in_order = |events: &[Event]| {
            let agents: Vec<AgentId> = events.iter().filter_map(|&e| event_agent(e)).collect();
            let groups: Vec<GroupId> = events
                .iter()
                .filter_map(|&e| match e {
                    Event::GroupArrived(group) => Some(group),
                    _ => None,
                })
                .collect();
            let first_group = events.iter().position(|e| event_agent(*e).is_none());
            agents.windows(2).all(|pair| pair[0] <= pair[1])
                && groups.windows(2).all(|pair| pair[0] < pair[1])
                && first_group
                    .is_none_or(|at| events[at..].iter().all(|e| event_agent(*e).is_none()))
        };
        if !in_order(&events) {
            self.fail(&format!(
                "tick {}: events out of order: {events:?}",
                self.tick
            ));
        }
        for &event in &events {
            if let Event::Arrived(id) = event {
                let i = self.units.iter().position(|unit| unit.id == id).unwrap();
                self.arrivals[i] += 1;
                if self.arrivals[i] > self.routes[i] {
                    self.fail(&format!(
                        "tick {}: unit {} arrived {} times on {} routes",
                        self.tick, self.units[i].letter, self.arrivals[i], self.routes[i]
                    ));
                }
            }
        }
        self.tick += 1;
    }

    /// The most, in micrometres, that unit `i` can be pushed in a tick: each
    /// unit that could have overlapped it after its step pushes by at most
    /// the two radii together, all of them at the stiffness.
    fn push_allowed(&self, i: usize, before: &[Seen]) -> i64 {
        let mut total = 0;
        for (j, other) in self.units.iter().enumerate() {
            if j == i {
                continue;
            }
            let radii = i64::from(self.units[i].limits.radius + other.limits.radius) * 1000;
            let steps = i64::from(self.units[i].limits.top_speed + other.limits.top_speed) + 4000;
            let (dx, dy) = (
                before[i].exact.0 - before[j].exact.0,
                before[i].exact.1 - before[j].exact.1,
            );
            if i128::from(dx) * i128::from(dx) + i128::from(dy) * i128::from(dy)
                < i128::from(radii + steps) * i128::from(radii + steps)
            {
                total += radii * i64::from(self.settings.stiffness.min(1000)) / 1000;
            }
        }
        total
    }

    /// Whether a point is deep inside a blocked cell of the map.
    fn blocked_at(&self, q: Point) -> bool {
        let (cx, cy) = (
            (q.x - self.map.origin.x).div_euclid(M),
            (q.y - self.map.origin.y).div_euclid(M),
        );
        for y in cy - 1..=cy + 1 {
            for x in cx - 1..=cx + 1 {
                if x < 0 || y < 0 || x >= self.map.width as i32 || y >= self.map.height as i32 {
                    continue;
                }
                let cell = y as usize * self.map.width + x as usize;
                if self.map.blocked[cell] && deep_inside(&self.map.cell_corners(cell), q) {
                    return true;
                }
            }
        }
        false
    }

    /// A text picture of the map as it was after tick `tick`: blocked cells
    /// as `#`, units as their letters (`*` where several are in a cell).
    pub fn picture(&self, tick: usize) -> String {
        let seen = self.trace.get(tick).unwrap_or(&self.before);
        let mut text = String::new();
        for row in (0..self.map.height).rev() {
            for column in 0..self.map.width {
                let cell = row * self.map.width + column;
                let here: Vec<char> = self
                    .units
                    .iter()
                    .zip(seen)
                    .filter(|(_, s)| {
                        let at = s.at.point;
                        let (x, y) = (
                            (at.x - self.map.origin.x).div_euclid(M),
                            (at.y - self.map.origin.y).div_euclid(M),
                        );
                        x == column as i32 && y == row as i32
                    })
                    .map(|(unit, _)| unit.letter)
                    .collect();
                text.push(match here.len() {
                    0 if self.map.blocked[cell] => '#',
                    0 => '.',
                    1 => here[0],
                    _ => '*',
                });
            }
            text.push('\n');
        }
        for (unit, s) in self.units.iter().zip(seen) {
            text.push_str(&format!(
                "{}: {:?} at {:?}, speed {}, {:?}\n",
                unit.letter, unit.id, s.at.point, s.speed, s.status
            ));
        }
        text
    }

    /// Panics with `why` and a picture of the last tick run.
    pub fn fail(&self, why: &str) -> ! {
        let last = self.trace.len().saturating_sub(1);
        panic!("{why}\nafter tick {last}:\n{}", self.picture(last))
    }

    /// Checks something about the scenario as it stands, and fails with a
    /// picture if it does not hold.
    pub fn require(&self, ok: bool, why: impl FnOnce() -> String) {
        if !ok {
            self.fail(&why());
        }
    }

    /// The distance in micrometres between units `a` and `b` (by place)
    /// after tick `tick`.
    pub fn gap(&self, tick: usize, a: usize, b: usize) -> f64 {
        let (p, q) = (self.trace[tick][a].exact, self.trace[tick][b].exact);
        ((p.0 - q.0) as f64).hypot((p.1 - q.1) as f64)
    }

    /// The least distance in micrometres between two units over the run.
    pub fn closest(&self, a: usize, b: usize) -> f64 {
        (0..self.trace.len())
            .map(|tick| self.gap(tick, a, b))
            .fold(f64::MAX, f64::min)
    }

    /// The radii of two units together, in micrometres.
    pub fn radii(&self, a: usize, b: usize) -> f64 {
        f64::from(self.units[a].limits.radius + self.units[b].limits.radius) * 1000.0
    }

    /// How far, in micrometres, the units overlap at most, over the run,
    /// ignoring the first `skip` ticks.
    pub fn worst_overlap(&self, a: usize, b: usize, skip: usize) -> f64 {
        (skip..self.trace.len())
            .map(|tick| self.radii(a, b) - self.gap(tick, a, b))
            .fold(f64::MIN, f64::max)
    }

    /// The status of unit `unit` after the last tick.
    pub fn status(&self, unit: usize) -> Option<Status> {
        self.trace.last().unwrap_or(&self.before)[unit].status
    }

    /// Where unit `unit` is after the last tick.
    pub fn at(&self, unit: usize) -> Point {
        self.trace.last().unwrap_or(&self.before)[unit].at.point
    }

    /// Ticks after which every unit that is still on its way has arrived:
    /// the tick of its `Arrived` event, for each unit that had one.
    pub fn arrival_tick(&self, unit: usize) -> Option<u64> {
        let id = self.units[unit].id;
        self.events
            .iter()
            .find(|&&(_, event)| event == Event::Arrived(id))
            .map(|&(tick, _)| tick)
    }

    /// Puts unit `unit` (by place) at `point` between ticks, as a game does
    /// when it teleports a unit, so that the next tick's checks start from
    /// there.
    pub fn place(&mut self, unit: usize, point: Point) {
        let id = self.units[unit].id;
        assert!(self.crowd.place(id, standing(&self.mesh, point)));
        let view = self.crowd.agent(id).unwrap();
        let now = seen(&view, crowd_exact(&self.crowd, id));
        match self.trace.last_mut() {
            Some(last) => last[unit] = now,
            None => self.before[unit] = now,
        }
    }

    /// Lays an obstacle on the mesh, planning nothing, and tells the crowd.
    pub fn lay(&mut self, shape: &[Point], kind: ObstacleKind) -> ObstacleId {
        let id = self.mesh.add_obstacle(shape, kind).unwrap();
        self.crowd.obstacles_changed();
        id
    }
}

/// Sends the units `members` of `crowd` as one group to `goal` the way a game
/// would: one route from the first of them, as many spots round the goal
/// `spacing` apart as there are units, and each unit the spot that [`assign`]
/// gives it. Returns the group and each member's spot, in the order the
/// members were given, or `None` if there is no route, there is no room for
/// as many spots as units, or the crowd refuses the group.
pub fn send_group_to(
    mesh: &NavMesh,
    crowd: &mut Crowd,
    members: &[AgentId],
    goal: Point,
    spacing: Coord,
) -> Option<(GroupId, Vec<Point>)> {
    let views: Vec<AgentView> = members
        .iter()
        .map(|&id| crowd.agent(id))
        .collect::<Option<_>>()?;
    let from = views.first()?.at;
    let path = mesh.find_path_toward(from.point, goal, 3000).ok()?;
    let spots = mesh.spots_round(from, goal, members.len(), spacing);
    if spots.len() < members.len() {
        return None;
    }
    let here: Vec<Point> = views.iter().map(|view| view.at.point).collect();
    let there: Vec<Point> = spots.iter().map(|spot| spot.point).collect();
    let mine: Vec<Location> = assign(&here, &there).iter().map(|&k| spots[k]).collect();
    let id = crowd.move_group(&[mesh], members, path, &mine)?;
    Some((id, mine.iter().map(|spot| spot.point).collect()))
}

/// A unit's plan: where it starts and where it is sent.
#[derive(Clone, Copy, Debug)]
pub struct Plan {
    pub letter: char,
    pub start: Point,
    pub goal: Option<Point>,
    pub weight: u16,
}

fn seen(view: &AgentView, exact: (i64, i64)) -> Seen {
    Seen {
        at: view.at,
        exact,
        velocity: view.velocity,
        heading: view.heading,
        speed: view.speed,
        status: view.status,
    }
}

/// A unit's position in micrometres, from the whole millimetres a crowd
/// gives.
fn crowd_exact(crowd: &Crowd, id: AgentId) -> (i64, i64) {
    let at = crowd.agent(id).unwrap().at.point;
    (i64::from(at.x) * 1000, i64::from(at.y) * 1000)
}

/// The unit an event is about, or `None` for the event of a group.
fn event_agent(event: Event) -> Option<AgentId> {
    match event {
        Event::Corner { agent, .. } => Some(agent),
        Event::Arrived(id) | Event::Stalled(id) | Event::NeedsRoute(id) => Some(id),
        Event::GroupArrived(_) => None,
    }
}

/// How high the deck of [`flyover`] is over its road.
pub const FLYOVER_DECK: Coord = 20 * M;

/// How high the platform of [`platform`] is over its plaza.
pub const PLATFORM_TOP: Coord = 6 * M;

/// A mesh of polygons that each have their own vertices, from corners given
/// in metres as `(x, y, height)`, counter-clockwise.
fn mesh_in_metres(polygons: &[&[(i32, i32, i32)]]) -> NavMesh {
    let mut vertices = Vec::new();
    let mut heights = Vec::new();
    let mut lists: Vec<Vec<u32>> = Vec::new();
    for corners in polygons {
        let first = vertices.len() as u32;
        for &(x, y, height) in *corners {
            vertices.push(p(x * M, y * M));
            heights.push(height * M);
        }
        lists.push((first..vertices.len() as u32).collect());
    }
    NavMesh::from_polygons_with_heights(&vertices, &heights, &lists).expect("a mesh")
}

/// The nine polygons of [`flyover`], as corners in metres, in its order.
fn flyover_polygons() -> [&'static [(i32, i32, i32)]; 9] {
    const D: i32 = FLYOVER_DECK / M;
    [
        &[(0, 0, 0), (27, 0, 0), (27, 6, 0), (0, 6, 0)],
        &[(27, 0, 0), (33, 0, 0), (33, 6, 0), (27, 6, 0)],
        &[(33, 0, 0), (54, 0, 0), (54, 6, 0), (33, 6, 0)],
        &[(54, 0, 0), (60, 0, 0), (60, 6, 0), (54, 6, 0)],
        &[(54, 6, 0), (60, 6, 0), (60, 30, D), (54, 30, D)],
        &[(54, 30, D), (60, 30, D), (60, 36, D), (54, 36, D)],
        &[(33, 30, D), (54, 30, D), (54, 36, D), (33, 36, D)],
        &[(27, 30, D), (33, 30, D), (33, 36, D), (27, 36, D)],
        &[(27, -30, D), (33, -30, D), (33, 30, D), (27, 30, D)],
    ]
}

/// A road along x with a deck that crosses over it along y, joined by a loop.
/// The road is at height 0, the deck at [`FLYOVER_DECK`], and polygon 4 is the
/// ramp between them. Polygon 1 is the road under the deck and polygon 8 the
/// deck's span.
pub fn flyover() -> NavMesh {
    mesh_in_metres(&flyover_polygons())
}

/// The same flyover with its nine polygons in the opposite order, so that
/// polygon `8 - k` here is polygon `k` of [`flyover`]: the deck's span is
/// polygon 0, which is lower than polygon 7, the road under it.
pub fn flyover_reversed() -> NavMesh {
    let mut polygons = flyover_polygons();
    polygons.reverse();
    mesh_in_metres(&polygons)
}

/// A plaza with a platform over part of it, reached by a ramp whose foot is on
/// the plaza's west side. The plaza is at height 0 and the platform at
/// [`PLATFORM_TOP`]. Polygon 3 is the plaza under the platform, 4 the ramp and
/// 5 the platform.
///
/// The ramp is 2 m wide, and the gap in the plaza and the platform that it
/// runs through is 4 m: a mesh is shrunk by the radius of its unit, so every
/// wall of it has a thickness, and the ramp has a wall 1 m thick on each side.
/// Polygon 0, the west part of the plaza, has the edges (10 m, 8 m) to
/// (10 m, 9 m) and (10 m, 11 m) to (10 m, 12 m) as walls, and joins the ramp only
/// along (10 m, 9 m) to (10 m, 11 m); the platform has walls along (20 m, 8 m)
/// to (20 m, 9 m) and (20 m, 11 m) to (20 m, 12 m), and joins the ramp along
/// (20 m, 9 m) to (20 m, 11 m). A route to the platform from the plaza turns at
/// the end of the wall, (10 m, 8 m), and at the foot of the ramp, (10 m, 9 m).
/// For a ramp that lies flush against the plaza, with a wall of no thickness
/// between, see [`platform_with_a_flush_ramp`].
pub fn platform() -> NavMesh {
    const TOP: i32 = PLATFORM_TOP / M;
    mesh_in_metres(&[
        &[
            (0, 0, 0),
            (10, 0, 0),
            (10, 8, 0),
            (10, 9, 0),
            (10, 11, 0),
            (10, 12, 0),
            (10, 20, 0),
            (0, 20, 0),
        ],
        &[(10, 0, 0), (40, 0, 0), (40, 8, 0), (16, 8, 0), (10, 8, 0)],
        &[
            (10, 12, 0),
            (16, 12, 0),
            (40, 12, 0),
            (40, 20, 0),
            (10, 20, 0),
        ],
        &[(16, 8, 0), (40, 8, 0), (40, 12, 0), (16, 12, 0)],
        &[(10, 9, 0), (20, 9, TOP), (20, 11, TOP), (10, 11, 0)],
        &[
            (20, 8, TOP),
            (38, 8, TOP),
            (38, 12, TOP),
            (20, 12, TOP),
            (20, 11, TOP),
            (20, 9, TOP),
        ],
    ])
}

/// [`platform`] with its ramp as wide as the gap it runs through, 4 m, so that
/// the ramp lies flush against the plaza on each side with a wall between that
/// has no thickness: the plaza polygons 1 and 2 end on the lines (10 m, 8 m) to
/// (16 m, 8 m) and (10 m, 12 m) to (16 m, 12 m), which the ramp's sides lie on,
/// and the platform ends on the lines of the ramp's sides too. A mesh shrunk by
/// the radius of its unit has no such wall (see "One point, two polygons" under
/// Limits in the README). The polygons and their order are those of
/// [`platform`], and the ramp is polygon 4.
pub fn platform_with_a_flush_ramp() -> NavMesh {
    const TOP: i32 = PLATFORM_TOP / M;
    mesh_in_metres(&[
        &[
            (0, 0, 0),
            (10, 0, 0),
            (10, 8, 0),
            (10, 12, 0),
            (10, 20, 0),
            (0, 20, 0),
        ],
        &[(10, 0, 0), (40, 0, 0), (40, 8, 0), (16, 8, 0), (10, 8, 0)],
        &[
            (10, 12, 0),
            (16, 12, 0),
            (40, 12, 0),
            (40, 20, 0),
            (10, 20, 0),
        ],
        &[(16, 8, 0), (40, 8, 0), (40, 12, 0), (16, 12, 0)],
        &[(10, 8, 0), (20, 8, TOP), (20, 12, TOP), (10, 12, 0)],
        &[(20, 8, TOP), (38, 8, TOP), (38, 12, TOP), (20, 12, TOP)],
    ])
}

/// What one cell of a [`BlockMap`] holds.
#[derive(Clone, Copy, Default)]
struct BlockCell {
    ground: bool,
    deck: bool,
    /// The way a ramp climbs, as a step in cells, if the cell is a ramp.
    ramp: Option<(i32, i32)>,
    /// Whether the cell is the ground at the foot of a ramp, which must stay.
    landing: bool,
    /// Whether the cell is beside a ramp, and must hold nothing.
    beside: bool,
}

/// A map of two storeys on a grid of square cells, made from a seed.
///
/// Each cell holds ground at height 0, a deck at [`BlockMap::RISE`], both
/// (the deck passes over the ground), a ramp, or nothing. Every polygon is one
/// cell with its own four vertices, so every shared edge is a whole edge. A
/// ramp has one edge at 0 and the opposite edge at the rise, with ground
/// across the low one and a deck across the high one, and holds nothing else.
/// The storeys are joined only by ramps, because the mesh links edges by
/// position and height.
///
/// The two cells beside a ramp, to the left and to the right of the way it
/// climbs, hold nothing: no ground, no deck and no ramp. A mesh is shrunk by
/// the radius of its unit, so every wall of it has a thickness, and the walls
/// at the sides of a ramp are a cell thick. Ground, a deck or another ramp
/// against the side of a ramp would be a wall with no thickness between two
/// surfaces that are at about one height and do not join, and a route can turn
/// round the end of such a wall in one point, where a unit may be on the
/// polygon that does not lead on. A ramp at the edge of the grid has no cell on
/// that side.
///
/// A seed makes ground on most cells and two or three straight decks, each a
/// run of cells that passes over the ground, with a ramp at each end down to
/// ground and the cells beside each ramp cleared.
pub struct BlockMap {
    pub mesh: NavMesh,
    /// Where the corner of the grid, the bottom-left corner of cell `(0, 0)`, is.
    pub origin: Point,
    ground: Vec<Option<PolyId>>,
    deck: Vec<Option<PolyId>>,
    ramp: Vec<Option<PolyId>>,
    ramps: Vec<PolyId>,
    landings: Vec<(usize, usize)>,
    /// The cells beside the ramps that are on the grid.
    beside: Vec<(usize, usize)>,
}

impl BlockMap {
    /// Cells across.
    pub const COLS: usize = 12;
    /// Cells up.
    pub const ROWS: usize = 10;
    /// The side of a cell, in millimetres.
    pub const CELL: Coord = 4 * M;
    /// How much higher storey 1 is than storey 0, in millimetres.
    pub const RISE: Coord = 6 * M;

    /// How many layouts a seed may try before it is given up.
    const DRAWS: usize = 200;
    /// How many places one deck may try before the layout is given up.
    const PLACES: usize = 40;

    /// The map of a seed, with the corner of its grid at the origin. A layout
    /// that breaks a rule is drawn again from the generator, a bounded number
    /// of times.
    pub fn new(seed: u64) -> Self {
        Self::at(seed, p(0, 0))
    }

    /// The map of a seed with the corner of its grid at `origin`: the map of
    /// [`BlockMap::new`], moved by whole millimetres. The layout does not depend
    /// on `origin`.
    pub fn at(seed: u64, origin: Point) -> Self {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        for _ in 0..Self::DRAWS {
            if let Some(map) = Self::draw(&mut rng, origin) {
                return map;
            }
        }
        panic!("no block map for seed {seed} in {} draws", Self::DRAWS);
    }

    /// One try at a layout. `None` if a rule is broken.
    fn draw(rng: &mut Rng, origin: Point) -> Option<Self> {
        let mut cells = vec![BlockCell::default(); Self::COLS * Self::ROWS];
        for cell in &mut cells {
            cell.ground = rng.below(100) < 85;
        }
        for _ in 0..2 + rng.below(2) {
            Self::lay_deck(rng, &mut cells)?;
        }
        Self::build(&cells, origin)
    }

    fn index(col: usize, row: usize) -> usize {
        row * Self::COLS + col
    }

    /// The cells on the grid beside the cell `(col, row)` of a ramp that
    /// climbs along `along`: to its left and to its right.
    fn beside(col: i32, row: i32, along: (i32, i32)) -> Vec<(usize, usize)> {
        let across = (along.1.abs(), along.0.abs());
        [-1, 1]
            .into_iter()
            .map(|side| (col + side * across.0, row + side * across.1))
            .filter(|&(c, r)| {
                (0..Self::COLS as i32).contains(&c) && (0..Self::ROWS as i32).contains(&r)
            })
            .map(|(c, r)| (c as usize, r as usize))
            .collect()
    }

    /// Lays one straight deck of 4 to 7 cells, the first and the last of them
    /// ramps, with a cell of ground beyond each end, and clears the cells beside
    /// the ramps. `None` if it finds no place for it: a place is refused if it
    /// needs a cell that another deck's ramp has cleared, or clears a cell
    /// that holds a deck or a ramp, or the ground at the foot of a ramp.
    fn lay_deck(rng: &mut Rng, cells: &mut [BlockCell]) -> Option<()> {
        for _ in 0..Self::PLACES {
            let along: (i32, i32) = if rng.below(2) == 0 { (1, 0) } else { (0, 1) };
            let length = 4 + rng.below(4);
            // Cell `k` of the run is `start + k * along`, from -1 (the ground
            // before the first ramp) to `length` (the ground after the last).
            let start = (
                along.0 as usize + rng.below(Self::COLS - along.0 as usize * (length + 1)),
                along.1 as usize + rng.below(Self::ROWS - along.1 as usize * (length + 1)),
            );
            let at = |k: i32| {
                let (col, row) = (start.0 as i32 + k * along.0, start.1 as i32 + k * along.1);
                Self::index(col as usize, row as usize)
            };
            let last = length as i32 - 1;
            let landings = [at(-1), at(last + 1)];
            let ramps = [at(0), at(last)];
            // The cells beside the two ramps.
            let sides: Vec<usize> = [(0, along), (last, (-along.0, -along.1))]
                .into_iter()
                .flat_map(|(k, step)| {
                    let (col, row) = (start.0 as i32 + k * along.0, start.1 as i32 + k * along.1);
                    Self::beside(col, row, step)
                })
                .map(|(col, row)| Self::index(col, row))
                .collect();
            let free = landings.iter().all(|&i| cells[i].ground)
                && ramps.iter().all(|&i| {
                    cells[i].ramp.is_none()
                        && !cells[i].deck
                        && !cells[i].landing
                        && !cells[i].beside
                })
                && (1..last).all(|k| cells[at(k)].ramp.is_none() && !cells[at(k)].beside)
                && sides.iter().all(|&i| {
                    let cell = cells[i];
                    !cell.deck && cell.ramp.is_none() && !cell.landing && !landings.contains(&i)
                });
            if free {
                cells[at(0)].ramp = Some(along);
                cells[at(last)].ramp = Some((-along.0, -along.1));
                for i in ramps {
                    cells[i].ground = false;
                }
                for i in sides {
                    cells[i].ground = false;
                    cells[i].beside = true;
                }
                for i in landings {
                    cells[i].landing = true;
                }
                for k in 1..last {
                    cells[at(k)].deck = true;
                }
                return Some(());
            }
        }
        None
    }

    /// Turns a layout into a mesh. `None` if a rule is broken: a ramp that
    /// has no ground below it or no deck above it, a ramp with ground, a deck
    /// or a ramp in a cell beside it, a deck that cannot be reached from the
    /// ground, or no cell with both storeys.
    fn build(cells: &[BlockCell], origin: Point) -> Option<Self> {
        let mut vertices = Vec::new();
        let mut heights = Vec::new();
        let mut polygons: Vec<[u32; 4]> = Vec::new();
        let mut square = |col: usize, row: usize, corners: [Coord; 4]| {
            let first = vertices.len() as u32;
            for ((dx, dy), height) in [(0, 0), (1, 0), (1, 1), (0, 1)].into_iter().zip(corners) {
                let (x, y) = (
                    origin.x + (col + dx) as i32 * Self::CELL,
                    origin.y + (row + dy) as i32 * Self::CELL,
                );
                vertices.push(p(x, y));
                heights.push(height);
            }
            polygons.push([first, first + 1, first + 2, first + 3]);
            PolyId(polygons.len() as u32 - 1)
        };
        let none = vec![None; cells.len()];
        let (mut ground, mut deck, mut ramp) = (none.clone(), none.clone(), none);
        let (mut ramps, mut landings, mut beside) = (Vec::new(), Vec::new(), Vec::new());
        for row in 0..Self::ROWS {
            for col in 0..Self::COLS {
                let (i, cell) = (Self::index(col, row), cells[Self::index(col, row)]);
                if cell.ground {
                    ground[i] = Some(square(col, row, [0; 4]));
                }
                if cell.deck {
                    deck[i] = Some(square(col, row, [Self::RISE; 4]));
                }
                let Some(step) = cell.ramp else { continue };
                // A corner is on the high edge when it is on the side the
                // ramp climbs towards.
                let corners = [(0, 0), (1, 0), (1, 1), (0, 1)].map(|(x, y)| {
                    let high = (step.0 == 1 && x == 1)
                        || (step.0 == -1 && x == 0)
                        || (step.1 == 1 && y == 1)
                        || (step.1 == -1 && y == 0);
                    if high { Self::RISE } else { 0 }
                });
                let poly = square(col, row, corners);
                ramp[i] = Some(poly);
                ramps.push(poly);
                // The ground below the ramp must exist, and so must the deck
                // above it.
                let cell_at = |(c, r): (i32, i32)| {
                    let inside =
                        (0..Self::COLS as i32).contains(&c) && (0..Self::ROWS as i32).contains(&r);
                    inside.then_some((c as usize, r as usize))
                };
                let below = cell_at((col as i32 - step.0, row as i32 - step.1))?;
                let above = cell_at((col as i32 + step.0, row as i32 + step.1))?;
                if !cells[Self::index(below.0, below.1)].ground
                    || !cells[Self::index(above.0, above.1)].deck
                {
                    return None;
                }
                landings.push(below);
                // And the cells beside it must hold nothing.
                for (c, r) in Self::beside(col as i32, row as i32, step) {
                    let side = cells[Self::index(c, r)];
                    if side.ground || side.deck || side.ramp.is_some() {
                        return None;
                    }
                    beside.push((c, r));
                }
            }
        }
        let mesh = NavMesh::from_polygons_with_heights(&vertices, &heights, &polygons).ok()?;
        let both = cells.iter().any(|cell| cell.ground && cell.deck);

        // Each ramp joins the ground it lands on to its deck, and every deck
        // cell is on an island with such a ramp.
        let on_ground = |ramp: PolyId, &(col, row): &(usize, usize)| {
            ground[Self::index(col, row)].map(|poly| mesh.island(poly)) == Some(mesh.island(ramp))
        };
        let landed = ramps.iter().zip(&landings).all(|(&r, l)| on_ground(r, l));
        let reached = deck.iter().flatten().all(|&poly| {
            let joins = |(&r, l): (&PolyId, &(usize, usize))| {
                mesh.island(r) == mesh.island(poly) && on_ground(r, l)
            };
            ramps.iter().zip(&landings).any(joins)
        });
        (both && landed && reached).then_some(Self {
            mesh,
            origin,
            ground,
            deck,
            ramp,
            ramps,
            landings,
            beside,
        })
    }

    /// The ground polygon of a cell, if it has ground.
    pub fn ground(&self, col: usize, row: usize) -> Option<PolyId> {
        self.ground[Self::index(col, row)]
    }

    /// The deck polygon of a cell, if it has a deck.
    pub fn deck(&self, col: usize, row: usize) -> Option<PolyId> {
        self.deck[Self::index(col, row)]
    }

    /// The ramp polygon of a cell, if it is a ramp.
    pub fn ramp(&self, col: usize, row: usize) -> Option<PolyId> {
        self.ramp[Self::index(col, row)]
    }

    /// Every ramp, in the order of the cells: bottom row first, and along each
    /// row.
    pub fn ramps(&self) -> &[PolyId] {
        &self.ramps
    }

    /// The cell of the ground at the foot of each ramp, as `(col, row)`, in
    /// the order of [`BlockMap::ramps`].
    pub fn landings(&self) -> &[(usize, usize)] {
        &self.landings
    }

    /// The cells beside the ramps, to the left and to the right of the way each
    /// climbs, that are on the grid, in the order of the ramps. They hold
    /// nothing.
    pub fn beside_ramps(&self) -> &[(usize, usize)] {
        &self.beside
    }

    /// The pairs of polygons that lie on the two sides of one edge of a cell,
    /// do not join, and are within `gap` millimetres of each other in height
    /// at some point of the edge: where a unit on one is at about the height of
    /// the other and a wall with no thickness is between them.
    pub fn walls_without_thickness(&self, gap: Coord) -> Vec<(PolyId, PolyId)> {
        let mesh = &self.mesh;
        let polygons = |col: usize, row: usize| {
            [
                self.ground(col, row),
                self.deck(col, row),
                self.ramp(col, row),
            ]
            .into_iter()
            .flatten()
            .collect::<Vec<_>>()
        };
        let height = |poly, point| i64::from(mesh.height_at(Location { poly, point }));
        let mut found = Vec::new();
        for row in 0..Self::ROWS {
            for col in 0..Self::COLS {
                // The cell to the east, and the one to the north, with the
                // two ends of the edge they share.
                let (x, y) = (
                    self.origin.x + col as i32 * Self::CELL,
                    self.origin.y + row as i32 * Self::CELL,
                );
                let across = [
                    (col + 1 < Self::COLS).then(|| {
                        (
                            (col + 1, row),
                            p(x + Self::CELL, y),
                            p(x + Self::CELL, y + Self::CELL),
                        )
                    }),
                    (row + 1 < Self::ROWS).then(|| {
                        (
                            (col, row + 1),
                            p(x, y + Self::CELL),
                            p(x + Self::CELL, y + Self::CELL),
                        )
                    }),
                ];
                for ((other_col, other_row), end, start) in across.into_iter().flatten() {
                    for a in polygons(col, row) {
                        for b in polygons(other_col, other_row) {
                            if mesh.neighbors(a).any(|across| across == Some(b)) {
                                continue;
                            }
                            let (d0, d1) = (
                                height(a, end) - height(b, end),
                                height(a, start) - height(b, start),
                            );
                            let near = d0 * d1 <= 0 || d0.abs().min(d1.abs()) <= i64::from(gap);
                            if near {
                                found.push((a, b));
                            }
                        }
                    }
                }
            }
        }
        found
    }

    /// Every cell that holds both ground and a deck over it.
    pub fn both_storeys(&self) -> Vec<(usize, usize)> {
        let cells = (0..Self::ROWS).flat_map(|row| (0..Self::COLS).map(move |col| (col, row)));
        cells
            .filter(|&(col, row)| self.ground(col, row).is_some() && self.deck(col, row).is_some())
            .collect()
    }

    /// The centre of a cell.
    pub fn centre(&self, col: usize, row: usize) -> Point {
        let middle = |cell: usize| cell as i32 * Self::CELL + Self::CELL / 2;
        p(self.origin.x + middle(col), self.origin.y + middle(row))
    }
}
