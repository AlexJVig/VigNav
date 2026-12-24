//! A town made from a seed, and one order across it: the measure of how a
//! crowd of two classes of unit crosses a town (Milestone 7). The order's crowd
//! has the settings of `CrowdSettings::for_radius` for its widest class, with
//! waiting and swapping spots on: see `Order`.
//!
//! The test suite (`town.rs` and `determinism.rs`) and the timing example
//! (`examples/timing.rs`, which includes this file with `#[path]`) share it, so
//! that there is one definition of the town and of the order. It needs the
//! crate and nothing else of the suite. All of it is exact integer arithmetic,
//! with a generator of its own: no floats, no hash containers.
//!
//! What is here is what both users call. What only the tests read carries a
//! narrow `#[allow(dead_code)]` on the item, with a comment that says that the
//! timing example does not need it.

use vignav::geom::grow_convex;
use vignav::{
    AgentId, AgentSpec, Angle, Coord, Crowd, CrowdSettings, Event, Kinematics, Layer, Location,
    NavMesh, ObstacleKind, Path, Point, Terrain, Turning, assign,
};

/// The side of a cell of the town, in millimetres: 4 m.
const CELL: i32 = 4000;
/// The town is 150 by 180 cells: 600 m by 720 m.
const COLS: usize = 150;
const ROWS: usize = 180;
/// A block is 10 to 18 cells (40 to 72 m) and a street 4 to 6 (16 to 24 m).
const BLOCK: (usize, usize) = (10, 18);
const STREET: (usize, usize) = (4, 6);
/// A cell rectangle, `(x0, y0, x1, y1)`, from its lowest corner up to but not
/// including its highest.
type Cells = (usize, usize, usize, usize);
/// The place the units start in, near the corner at the origin: 14 by 9 cells
/// (56 m by 36 m), which is the 10 by 6 grid of units 5 m apart (45 m by 25 m)
/// and a cell round it. Only these cells are cleared of buildings.
const START_PLACE: Cells = (2, 2, 16, 11);
/// The place of the goal, near the far corner: 14 by 10 cells, a cell more than
/// the start place, because with 14 by 9 the town of seed 1 has room for only
/// 45 spots 8 m apart, and the order needs 60.
const GOAL_PLACE: Cells = (COLS - 16, ROWS - 12, COLS - 2, ROWS - 2);
/// How long, in ticks, a unit of the order may wait behind units that are on
/// their way without it counting as a stall (`CrowdSettings::wait_ticks`): 15 s
/// at 20 ticks a second, three times `stall_ticks`. The order has it on because
/// the units queue in streets and at doors; the other crowd tests and the
/// timing example's crowds leave it off.
const WAIT_TICKS: u32 = 300;
/// How long, in ticks, a member of the order may get no nearer its spot before
/// it swaps spots with a mate that has arrived (`CrowdSettings::spot_swap_after`):
/// a second at 20 ticks a second, as `home_swap_after`. The order has it on
/// because the last members, and the large ones, cannot get between the mates
/// that stand on the spots 8 m apart round the goal.
const SPOT_SWAP_AFTER: u32 = 20;
/// The radius of the large units, in millimetres. They are the widest class of
/// the order, and a crowd has one set of settings, so this is the radius that
/// the order's settings are made for (`CrowdSettings::for_radius` advises the
/// radius of the widest unit of a crowd).
const WIDEST_RADIUS: Coord = 3500;
/// The units: 10 to a row, 6 rows, 5 m apart.
pub const UNITS: usize = 60;
const ROW_OF: usize = 10;
const GAP: i32 = 5000;
/// The props: about this many boxes of 2 to 4 m laid on the small units' mesh,
/// each grown by their radius, none within 30 m of either place.
const PROPS: usize = 40;
const PROP_CLEARANCE: i64 = 30_000;

/// A small fixed-seed generator (xorshift), so that a seed makes the same town
/// on every machine.
struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Self {
        // Never zero, which xorshift cannot leave.
        Self(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }

    fn below(&mut self, n: usize) -> usize {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        ((self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 33) % n as u64) as usize
    }

    /// A number from `least` to `most`, both included.
    fn between(&mut self, least: usize, most: usize) -> usize {
        least + self.below(most - least + 1)
    }
}

/// What a seed made, for the tests to say what a town is like.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Stats {
    /// The lots: the blocks between the streets.
    pub lots: usize,
    /// How many of them were left open, as squares.
    pub open_lots: usize,
    /// Pairs of built lots joined by a building across the street between
    /// them, so that the street is cut.
    pub joined: usize,
    /// Streets that a building fills halfway along, so that they end there.
    pub dead_ends: usize,
    /// Joins and dead ends given up, last first, because no way led from the
    /// start to the goal with them.
    pub dropped: usize,
    /// Props laid on the small units' mesh.
    pub props_laid: usize,
    /// Props that were not laid, because they left no way from the start to
    /// the goal for the small units.
    pub props_skipped: usize,
}

/// A town: blocks and streets on a grid of 4 m cells, a start and a goal near
/// opposite corners, and a mesh for small units and one for large ones.
pub struct Town {
    /// The cells: the blocked ones are buildings. The tests read it; the
    /// timing example does not need it.
    #[allow(dead_code)]
    pub terrain: Terrain,
    /// Ground for units 2 m in radius, with the props laid on it.
    pub small: NavMesh,
    /// Ground for units 3.5 m in radius. The props are not laid on it: large
    /// units crush them.
    pub large: NavMesh,
    /// Where the first unit of the order stands, the lowest corner of its
    /// grid of 10 by 6.
    pub start: Point,
    /// The goal of the order, in the middle of the place at the far corner.
    pub goal: Point,
    /// What the seed made. The tests read it; the timing example does not
    /// need it.
    #[allow(dead_code)]
    pub stats: Stats,
}

/// A way from `from` to `to` over `mesh`, if there is one: a route between the
/// places nearest to them.
pub fn way_across(mesh: &NavMesh, from: Point, to: Point) -> Option<Path> {
    let from = mesh.nearest(from, 30_000)?;
    let to = mesh.nearest(to, 30_000)?;
    mesh.find_path_between(from, to)
}

/// The lengths, in cells, of the stretches along one axis of the town: a
/// street, a block, a street, and so on, ending with a street. The first,
/// third, fifth and every other odd-numbered stretch is a street and the rest
/// are blocks. The lengths make `length` cells.
fn stretches(rng: &mut Rng, length: usize) -> Vec<usize> {
    let mut lengths = vec![rng.between(STREET.0, STREET.1)];
    let mut used = lengths[0];
    loop {
        let street = rng.between(STREET.0, STREET.1);
        let left = length - used;
        if left < BLOCK.0 + street {
            break;
        }
        let block = rng.between(BLOCK.0, BLOCK.1.min(left - street));
        lengths.extend([block, street]);
        used += block + street;
    }
    // What is left over widens the stretches that have room, one cell each,
    // from the last back; a stretch of the town that has none gets it all.
    let mut left = length - used;
    while left > 0 {
        let mut gave = false;
        for (k, stretch) in lengths.iter_mut().enumerate().rev() {
            let most = if k % 2 == 0 { STREET.1 } else { BLOCK.1 };
            if left > 0 && *stretch < most {
                *stretch += 1;
                left -= 1;
                gave = true;
            }
        }
        if !gave {
            let last = lengths.len() - 1;
            lengths[last] += left;
            left = 0;
        }
    }
    lengths
}

/// The cells of each stretch: `(from, to)`, to not included.
fn spans(lengths: &[usize]) -> Vec<(usize, usize)> {
    let mut from = 0;
    lengths
        .iter()
        .map(|&length| {
            from += length;
            (from - length, from)
        })
        .collect()
}

/// Sets every cell of `cells` to `value`.
fn fill(blocked: &mut [bool], cells: Cells, value: bool) {
    for y in cells.1..cells.3 {
        for x in cells.0..cells.2 {
            blocked[y * COLS + x] = value;
        }
    }
}

/// Whether free cells lead from `from` to `to`, a step to a side at a time.
fn connected(blocked: &[bool], from: (usize, usize), to: (usize, usize)) -> bool {
    let mut seen = vec![false; COLS * ROWS];
    let mut stack = vec![from];
    seen[from.1 * COLS + from.0] = true;
    while let Some((x, y)) = stack.pop() {
        if (x, y) == to {
            return true;
        }
        let around = [
            (x.wrapping_sub(1), y),
            (x + 1, y),
            (x, y.wrapping_sub(1)),
            (x, y + 1),
        ];
        for (nx, ny) in around {
            if nx < COLS && ny < ROWS && !blocked[ny * COLS + nx] && !seen[ny * COLS + nx] {
                seen[ny * COLS + nx] = true;
                stack.push((nx, ny));
            }
        }
    }
    false
}

/// Where a row of `count` units `GAP` apart starts along one axis, so that it
/// stands in the middle of the place `low..high` (in cells), with a cell kept
/// clear at each end.
fn centred(low: usize, high: usize, count: usize) -> i32 {
    let room = (high - low - 2) as i32 * CELL - (count as i32 - 1) * GAP;
    (low as i32 + 1) * CELL + room / 2
}

/// How far, in millimetres squared, `at` is from the cells `place`.
fn dist_sq_to(place: Cells, at: Point) -> i64 {
    let cell = i64::from(CELL);
    let far = |low: usize, high: usize, q: i32| {
        let (low, high, q) = (low as i64 * cell, high as i64 * cell, i64::from(q));
        (low - q).max(q - high).max(0)
    };
    let (dx, dy) = (far(place.0, place.2, at.x), far(place.1, place.3, at.y));
    dx * dx + dy * dy
}

impl Town {
    /// The town that `seed` makes, the same on every machine.
    ///
    /// Streets and blocks are laid out along each axis, and the blocks are the
    /// lots of a grid. One lot in eight stays open. Where two lots that are
    /// built face each other across a street, one pair in six is joined by a
    /// building across the street, and one join in four of those fills the
    /// street only halfway along, so that the rest of it is a dead end. Joins
    /// are given up, last first, until there is a way from the start to the
    /// goal over the cells. The two places are cleared of buildings, and then
    /// the two meshes are made, and the props are laid on the small one.
    ///
    /// # Panics
    ///
    /// If there is no way across a mesh, which is a fault of the generator.
    pub fn new(seed: u64) -> Self {
        let mut rng = Rng::new(seed);
        let across = spans(&stretches(&mut rng, COLS));
        let up = spans(&stretches(&mut rng, ROWS));
        // The lots are the blocks, the odd stretches, in rows and columns.
        let (nx, ny) = (across.len() / 2, up.len() / 2);
        let lot = |i: usize, j: usize| -> Cells {
            (
                across[2 * i + 1].0,
                up[2 * j + 1].0,
                across[2 * i + 1].1,
                up[2 * j + 1].1,
            )
        };
        let built: Vec<bool> = (0..nx * ny).map(|_| rng.below(8) != 0).collect();

        // Joins across the streets between two lots that are built: the street
        // is the stretch between them, beside the lots. A dead end fills half
        // of it, from one end.
        let mut joins: Vec<(Cells, bool)> = Vec::new();
        let mut join = |rng: &mut Rng, street: Cells, along_x: bool| {
            if rng.below(6) != 0 {
                return;
            }
            if rng.below(4) != 0 {
                joins.push((street, false));
                return;
            }
            let from_start = rng.below(2) == 0;
            let (low, high) = if along_x {
                (street.0, street.2)
            } else {
                (street.1, street.3)
            };
            let half = (high - low) / 2;
            let (low, high) = if from_start {
                (low, low + half)
            } else {
                (high - half, high)
            };
            joins.push((
                if along_x {
                    (low, street.1, high, street.3)
                } else {
                    (street.0, low, street.2, high)
                },
                true,
            ));
        };
        for j in 0..ny {
            for i in 0..nx - 1 {
                if built[j * nx + i] && built[j * nx + i + 1] {
                    let (left, right) = (lot(i, j), lot(i + 1, j));
                    join(&mut rng, (left.2, left.1, right.0, left.3), false);
                }
            }
        }
        for j in 0..ny - 1 {
            for i in 0..nx {
                if built[j * nx + i] && built[(j + 1) * nx + i] {
                    let (below, above) = (lot(i, j), lot(i, j + 1));
                    join(&mut rng, (below.0, below.3, below.2, above.1), true);
                }
            }
        }

        // The cells with the first `kept` joins laid.
        let start_cell = (
            START_PLACE.0 + (START_PLACE.2 - START_PLACE.0) / 2,
            START_PLACE.1 + (START_PLACE.3 - START_PLACE.1) / 2,
        );
        let goal_cell = (
            GOAL_PLACE.0 + (GOAL_PLACE.2 - GOAL_PLACE.0) / 2,
            GOAL_PLACE.1 + (GOAL_PLACE.3 - GOAL_PLACE.1) / 2,
        );
        let layout = |kept: usize| -> Vec<bool> {
            let mut blocked = vec![false; COLS * ROWS];
            for j in 0..ny {
                for i in 0..nx {
                    if built[j * nx + i] {
                        fill(&mut blocked, lot(i, j), true);
                    }
                }
            }
            for &(cells, _) in &joins[..kept] {
                fill(&mut blocked, cells, true);
            }
            fill(&mut blocked, START_PLACE, false);
            fill(&mut blocked, GOAL_PLACE, false);
            blocked
        };
        let mut kept = joins.len();
        while !connected(&layout(kept), start_cell, goal_cell) {
            assert!(
                kept > 0,
                "seed {seed}: no way across with every join given up"
            );
            kept -= 1;
        }
        let blocked = layout(kept);
        let dropped = joins.len() - kept;
        let dead_ends = joins[..kept].iter().filter(|&&(_, dead)| dead).count();

        let mut terrain = Terrain::new(Point::new(0, 0), CELL, COLS, ROWS).expect("a terrain");
        for (cell, _) in blocked.iter().enumerate().filter(|&(_, &b)| b) {
            terrain.set_blocked(cell % COLS, cell / COLS, true);
        }
        let mut small = terrain
            .generate(&Layer::new(2000, 1000))
            .expect("a mesh for small units");
        let large = terrain
            .generate(&Layer::new(3500, 500))
            .expect("a mesh for large units");

        // The grid of units stands in the middle of its place, and the goal is
        // the middle of the other.
        let start = Point::new(
            centred(START_PLACE.0, START_PLACE.2, ROW_OF),
            centred(START_PLACE.1, START_PLACE.3, UNITS / ROW_OF),
        );
        let goal = Point::new(
            (GOAL_PLACE.0 + GOAL_PLACE.2) as i32 * CELL / 2,
            (GOAL_PLACE.1 + GOAL_PLACE.3) as i32 * CELL / 2,
        );
        let middle = Point::new(
            start.x + (ROW_OF as i32 - 1) * GAP / 2,
            start.y + ((UNITS / ROW_OF) as i32 - 1) * GAP / 2,
        );
        assert!(
            way_across(&large, middle, goal).is_some(),
            "seed {seed}: no way across for large units"
        );
        assert!(
            way_across(&small, middle, goal).is_some(),
            "seed {seed}: no way across for small units"
        );

        // Props at street points: a point of a street whose cell and the two
        // cells round it are free, so that it is not against a building. A prop
        // that leaves the small units no way across is lifted again.
        let street_x: Vec<bool> = (0..COLS)
            .map(|x| across.iter().step_by(2).any(|&(a, b)| (a..b).contains(&x)))
            .collect();
        let street_y: Vec<bool> = (0..ROWS)
            .map(|y| up.iter().step_by(2).any(|&(a, b)| (a..b).contains(&y)))
            .collect();
        let street_point = |at: Point| -> bool {
            let (cx, cy) = ((at.x / CELL) as usize, (at.y / CELL) as usize);
            (street_x[cx] || street_y[cy])
                && cx >= 2
                && cy >= 2
                && cx + 2 < COLS
                && cy + 2 < ROWS
                && (cy - 2..=cy + 2).all(|y| (cx - 2..=cx + 2).all(|x| !blocked[y * COLS + x]))
        };
        let far = PROP_CLEARANCE * PROP_CLEARANCE;
        let (mut laid, mut skipped, mut chosen) = (0, 0, 0);
        for _ in 0..100_000 {
            if chosen == PROPS {
                break;
            }
            let at = Point::new(
                rng.below(COLS * CELL as usize) as i32,
                rng.below(ROWS * CELL as usize) as i32,
            );
            if !street_point(at)
                || dist_sq_to(START_PLACE, at) < far
                || dist_sq_to(GOAL_PLACE, at) < far
            {
                continue;
            }
            chosen += 1;
            let (wide, high) = (
                rng.between(2000, 4000) as i32 / 2,
                rng.between(2000, 4000) as i32 / 2,
            );
            let boxed = [
                Point::new(at.x - wide, at.y - high),
                Point::new(at.x + wide, at.y - high),
                Point::new(at.x + wide, at.y + high),
                Point::new(at.x - wide, at.y + high),
            ];
            let Ok(id) = small.add_obstacle(&grow_convex(&boxed, 2000), ObstacleKind::Blocked)
            else {
                skipped += 1;
                continue;
            };
            if way_across(&small, middle, goal).is_some() {
                laid += 1;
            } else {
                small.remove_obstacle(id);
                skipped += 1;
            }
        }
        assert_eq!(chosen, PROPS, "seed {seed}: too few places for the props");

        Self {
            terrain,
            small,
            large,
            start,
            goal,
            stats: Stats {
                lots: nx * ny,
                open_lots: built.iter().filter(|&&b| !b).count(),
                joined: kept - dead_ends,
                dead_ends,
                dropped,
                props_laid: laid,
                props_skipped: skipped,
            },
        }
    }
}

/// One order: 60 units of two classes, in a grid at the start, sent to the goal
/// as one group.
///
/// Even units are small (2 m in radius, weight 1, turning 6670 mrad/s) and
/// walk on layer 0, the small mesh; odd ones are large (3.5 m, weight 4,
/// 1820 mrad/s) and walk on layer 1. All go 9 m/s, speeding up by 4.5 m/s each
/// second and braking by 9, at 20 ticks a second. The meshes of a crowd are
/// `[&town.small, &town.large]`. The crowd has the settings that
/// `CrowdSettings::for_radius(3500)` makes, for the widest class (the default
/// settings with `follow.corner_reach`, `follow.arrive_reach`,
/// `follow.lost_reach` and `home_reach` seven times as long), with `wait_ticks`
/// 300: a unit held up by a unit ahead that is on its way waits up to 300
/// ticks without a stall counting; and `spot_swap_after` 20: a member that gets
/// no nearer its spot for 20 ticks swaps spots with a mate that has arrived.
pub struct Order {
    /// The crowd, with the group sent.
    pub crowd: Crowd,
    /// The units, in the order they were added: the unit of index `k` stands
    /// in place `k` of the grid, row by row from the start.
    pub units: Vec<AgentId>,
    /// The layer of each unit.
    layers: Vec<u16>,
    /// The route that each layer's members follow, small units' first. The
    /// tests read them, to say where the members first head; the timing
    /// example does not need them.
    #[allow(dead_code)]
    pub routes: Vec<Path>,
}

impl Order {
    /// Adds the 60 units to a crowd of the settings of
    /// `CrowdSettings::for_radius(3500)`, with `wait_ticks` at 300 and
    /// `spot_swap_after` at 20, at `nearest` their places in the grid, makes 60
    /// spots 8 m apart round the goal on the large mesh with `spots_round`,
    /// shares them out with `assign` (a small unit's spot is moved onto the
    /// small mesh with `nearest`), and sends one group of all 60 with
    /// `move_group_by_layer`: a route for each layer, each on its own mesh from
    /// the first member of the class to the goal, by `find_path_toward`.
    ///
    /// # Panics
    ///
    /// If a place, a spot or a route cannot be found, which would be a fault
    /// of the town.
    pub fn new(town: &Town) -> Self {
        Self::with_turning(town, Turning::Slowing)
    }

    /// [`new`](Order::new), with every unit of both classes turning as
    /// `turning` says.
    ///
    /// # Panics
    ///
    /// As [`new`](Order::new) does.
    pub fn with_turning(town: &Town, turning: Turning) -> Self {
        Self::with_beside_reach(town, turning, 0)
    }

    /// [`with_turning`](Order::with_turning), with the crowd's `beside_reach`
    /// at `beside_reach` mm; 0 is off, as above.
    ///
    /// # Panics
    ///
    /// As [`new`](Order::new) does.
    pub fn with_beside_reach(town: &Town, turning: Turning, beside_reach: Coord) -> Self {
        Self::with_retries(town, turning, beside_reach, 0)
    }

    /// [`with_beside_reach`](Order::with_beside_reach), with the crowd's
    /// `retries` at `retries`; 0 is off, as above.
    ///
    /// # Panics
    ///
    /// As [`new`](Order::new) does.
    pub fn with_retries(town: &Town, turning: Turning, beside_reach: Coord, retries: u32) -> Self {
        let meshes = [&town.small, &town.large];
        let mut crowd = Crowd::new(CrowdSettings {
            wait_ticks: WAIT_TICKS,
            spot_swap_after: SPOT_SWAP_AFTER,
            beside_reach,
            retries,
            ..CrowdSettings::for_radius(WIDEST_RADIUS)
        });
        let (mut units, mut layers) = (Vec::new(), Vec::new());
        for k in 0..UNITS {
            let large = k % 2 == 1;
            let (radius, turn, weight) = if large {
                (WIDEST_RADIUS, 1820, 4)
            } else {
                (2000, 6670, 1)
            };
            let layer = u16::from(large);
            let place = Point::new(
                town.start.x + (k % ROW_OF) as i32 * GAP,
                town.start.y + (k / ROW_OF) as i32 * GAP,
            );
            let at = meshes[usize::from(layer)]
                .nearest(place, 20_000)
                .expect("a place to stand");
            let limits = Kinematics {
                turning,
                ..Kinematics::per_second(radius, 9000, 4500, 9000, turn, 20)
            };
            units.push(crowd.add(
                AgentSpec {
                    layer,
                    limits,
                    weight,
                },
                at,
                Angle::ZERO,
            ));
            layers.push(layer);
        }

        // The spots are made on the large mesh round the goal, from where the
        // first large unit stands.
        let lead = crowd.agent(units[1]).expect("a unit").at;
        let spots = town.large.spots_round(lead, town.goal, UNITS, 8000);
        assert_eq!(spots.len(), UNITS, "room for a spot for each unit");
        let here: Vec<Point> = units
            .iter()
            .map(|&id| crowd.agent(id).expect("a unit").at.point)
            .collect();
        let there: Vec<Point> = spots.iter().map(|spot| spot.point).collect();
        let spots: Vec<Location> = assign(&here, &there)
            .iter()
            .zip(&layers)
            .map(|(&k, &layer)| {
                if layer == 0 {
                    town.small
                        .nearest(spots[k].point, 10_000)
                        .expect("a spot on the small mesh")
                } else {
                    spots[k]
                }
            })
            .collect();

        // A route for each class, on its own mesh, from its first member.
        let route_of = |layer: u16| {
            let first = units[layers
                .iter()
                .position(|&mine| mine == layer)
                .expect("a unit")];
            let at = crowd.agent(first).expect("a unit").at;
            meshes[usize::from(layer)]
                .find_path_toward(at.point, town.goal, 3000)
                .expect("a route to the goal")
        };
        let routes = vec![route_of(0), route_of(1)];
        let by_layer = [(0, routes[0].clone()), (1, routes[1].clone())];
        crowd
            .move_group_by_layer(&meshes, &units, &by_layer, &spots)
            .expect("a group");
        Self {
            crowd,
            units,
            layers,
            routes,
        }
    }

    /// Gives each unit that reports `Stalled` or `NeedsRoute` in `events` a
    /// new route, as the README tells a game to do: from its own place to its
    /// spot over its own mesh, with `set_member_route`. Returns how many
    /// routes were given.
    pub fn reroute(&mut self, town: &Town, events: &[Event]) -> usize {
        let meshes = [&town.small, &town.large];
        let mut given = 0;
        for &event in events {
            let (Event::Stalled(id) | Event::NeedsRoute(id)) = event else {
                continue;
            };
            let mesh = meshes[usize::from(self.layers[id.index() as usize])];
            let (Some(view), Some(spot)) = (self.crowd.agent(id), self.crowd.spot(id)) else {
                continue;
            };
            if let Some(path) = mesh.find_path_between(view.at, spot)
                && self.crowd.set_member_route(id, path)
            {
                given += 1;
            }
        }
        given
    }
}
