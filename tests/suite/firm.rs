//! Units that stand firm (`Crowd::set_firm`): a unit that a game has told to
//! stand firm makes room for nobody while it is at rest, takes none of a push
//! from another unit and does not walk home. Released, it is as any unit.
//!
//! The scenes of walkers that go past such a unit, and through a line and a
//! block of them, are on one rectangle of open ground, 200 r by 160 r for units
//! of radius r, for the three kinds of `turning_kinds` (0.5, 2 and 3.5 m in
//! radius), each slowing for its turns and driving with a pivot of a half turn.
//! Each of those 138 cases is run a second time, tick for tick beside the
//! first, with the units that stand not told but of weight 100, to the
//! walkers' 1: every unit is in the same place at every tick of the two.
//! `sides` runs these scenes too, with the two kinds of unit on two sides.
//!
//! No swap of homes is brought about here: that a unit that stands firm is not
//! taken for one is tested in `src/crowd.rs`, and the scenes of
//! `RECORDED_SIDES` in `determinism` hold it for a group of nine that swaps
//! homes after it has arrived.

use super::support::*;

/// The corner of the ground, but where a test moves it.
pub(super) const ORIGIN: Point = Point::new(0, 0);

// ------------------------------------------------------------ the scenes

/// A kind of unit and a way of turning.
#[derive(Clone, Copy)]
pub(super) struct Sort {
    kind: &'static str,
    turning: &'static str,
    pub(super) limits: Kinematics,
}

impl Sort {
    /// What an assertion calls a case of this sort.
    pub(super) fn name(self, case: Case) -> String {
        format!("{}, {}, {case:?}", self.kind, self.turning)
    }
}

/// The three kinds of `turning_kinds`, each slowing for its turns and driving
/// with a pivot of a half turn.
pub(super) fn sorts() -> Vec<Sort> {
    turning_kinds()
        .into_iter()
        .flat_map(|(kind, limits)| {
            [
                ("slowing", limits),
                ("drive180", limits.driving(Angle::HALF)),
            ]
            .map(|(turning, limits)| Sort {
                kind,
                turning,
                limits,
            })
        })
        .collect()
}

/// Every sort with every one of `cases`.
pub(super) fn every_sort<C: Copy>(cases: &[C]) -> Vec<(Sort, C)> {
    sorts()
        .into_iter()
        .flat_map(|sort| cases.iter().map(move |&case| (sort, case)))
        .collect()
}

/// What the units that stand are.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Stand {
    /// Units like any other.
    Plain,
    /// Units of weight 100, to the walkers' 1.
    Heavy,
    /// Units like any other, told to stand firm.
    Firm,
    /// Units like any other, on the first side, among walkers on the second.
    Sides(u16, u16),
}

/// Which units stand, and which walk where. Lengths are in radii.
#[derive(Clone, Copy, Debug)]
pub(super) enum Case {
    /// One unit stands, and a walker is sent past it, `k` north of its centre.
    /// It is sent again up to `replans` times when it reports `Stalled` or
    /// `NeedsRoute`.
    Pass { k: i32, replans: u32 },
    /// One unit stands, and a walker is sent to a point `k` west of its
    /// centre.
    GoalTaken { k: i32 },
    /// A row of 8 stands, north to south, `gap` apart edge to edge, and 24
    /// walkers are sent through it. With `round`, ground to be avoided lies
    /// under each that stands, so that routes go round.
    Line { gap: i32, round: bool },
    /// A block of 5 by 5 stands, `gap` apart, and 25 walkers are sent through
    /// it, with `round` as above.
    Block { gap: i32, round: bool },
}

impl Case {
    pub(super) fn ticks(self) -> u64 {
        match self {
            Case::Pass { .. } => 2000,
            Case::GoalTaken { .. } => 1200,
            Case::Line { .. } | Case::Block { .. } => 3000,
        }
    }

    /// How many times a walker that reports `Stalled` or `NeedsRoute` is sent
    /// again from where it is.
    fn replans(self) -> u32 {
        match self {
            Case::Pass { replans, .. } => replans,
            Case::GoalTaken { .. } => 0,
            Case::Line { .. } | Case::Block { .. } => 5,
        }
    }

    fn round(self) -> bool {
        matches!(
            self,
            Case::Line { round: true, .. } | Case::Block { round: true, .. }
        )
    }

    /// The places of the units that stand, from the middle of the ground, for
    /// units of radius `r`.
    fn posts(self, r: Coord) -> Vec<Point> {
        match self {
            Case::Pass { .. } | Case::GoalTaken { .. } => vec![p(0, 0)],
            Case::Line { gap, .. } => (0..8)
                .map(|k| p(0, (2 * k - 7) * (2 + gap) * r / 2))
                .collect(),
            Case::Block { gap, .. } => {
                let apart = (2 + gap) * r;
                (-2..=2)
                    .flat_map(|j| (-2..=2).map(move |i| p(i * apart, j * apart)))
                    .collect()
            }
        }
    }

    /// Where each walker starts and where it is sent, from the middle.
    fn walkers(self, r: Coord) -> Vec<(Point, Point)> {
        // A block of walkers `wide` from north to south by `deep` from east to
        // west, centres 3 r apart, centred 60 r west of the middle, each sent
        // 120 r east.
        let through = |wide: i32, deep: i32| {
            (0..deep)
                .flat_map(|column| (0..wide).map(move |row| (column, row)))
                .map(|(column, row)| {
                    let x = -60 * r + (2 * column - (deep - 1)) * 3 * r / 2;
                    let y = (2 * row - (wide - 1)) * 3 * r / 2;
                    (p(x, y), p(x + 120 * r, y))
                })
                .collect()
        };
        match self {
            Case::Pass { k, .. } => vec![(p(-40 * r, k * r), p(40 * r, k * r))],
            Case::GoalTaken { k } => vec![(p(-40 * r, 0), p(-k * r, 0))],
            Case::Line { .. } => through(4, 6),
            Case::Block { .. } => through(5, 5),
        }
    }
}

pub(super) struct Walker {
    pub(super) id: AgentId,
    goal: Point,
    /// Its first `Arrived`, `Stalled` or `NeedsRoute`.
    first: Option<Event>,
    /// The tick of its `Arrived`, counted from 0.
    arrived: Option<u64>,
    new_routes: u32,
}

/// A case being run.
pub(super) struct World {
    case: Case,
    pub(super) mesh: NavMesh,
    pub(super) crowd: Crowd,
    /// Every unit, in the order added: those that stand first.
    ids: Vec<AgentId>,
    /// Where each unit that stands was added.
    pub(super) posts: Vec<Point>,
    pub(super) walkers: Vec<Walker>,
    events: Vec<Event>,
    ticks: u64,
    /// The most that a unit that stands has been from where it was added, at
    /// the end of any tick.
    pub(super) off: i64,
    /// The most that a walker has been inside a unit that stands, at the end
    /// of any tick, and at the end of the last.
    deepest: i64,
    inside: i64,
    /// The radius of every unit of the case.
    radius: Coord,
}

impl World {
    /// The case on ground whose corner is at `origin`, with every walker sent
    /// and no tick run.
    pub(super) fn new(sort: Sort, case: Case, stand: Stand, origin: Point) -> Self {
        let settings = CrowdSettings::for_radius(sort.limits.radius);
        Self::with_settings(sort, case, stand, origin, settings)
    }

    /// [`new`](World::new), with a crowd of `settings`.
    pub(super) fn with_settings(
        sort: Sort,
        case: Case,
        stand: Stand,
        origin: Point,
        settings: CrowdSettings,
    ) -> Self {
        let r = sort.limits.radius;
        let (width, height) = (200 * r, 160 * r);
        let from_corner = |q: Point| p(origin.x + q.x, origin.y + q.y);
        let from_middle = |q: Point| from_corner(p(width / 2 + q.x, height / 2 + q.y));
        let corners = [p(0, 0), p(width, 0), p(width, height), p(0, height)].map(from_corner);
        let mut mesh = NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]]).unwrap();
        let posts: Vec<Point> = case.posts(r).into_iter().map(from_middle).collect();
        if case.round() {
            // A square of half a side of 2.5 r under each, laid before any
            // unit is added.
            let half = 5 * r / 2;
            let mut edit = mesh.edit_obstacles();
            for &c in &posts {
                let square = [
                    p(c.x - half, c.y - half),
                    p(c.x + half, c.y - half),
                    p(c.x + half, c.y + half),
                    p(c.x - half, c.y + half),
                ];
                edit.add(&square, ObstacleKind::Avoid).unwrap();
            }
        }
        let mut world = Self {
            case,
            mesh,
            crowd: Crowd::new(settings),
            ids: Vec::new(),
            posts: posts.clone(),
            walkers: Vec::new(),
            events: Vec::new(),
            ticks: 0,
            off: 0,
            deepest: 0,
            inside: 0,
            radius: r,
        };
        for post in posts {
            let weight = if stand == Stand::Heavy { 100 } else { 1 };
            let id = world.add(sort.limits, post, weight);
            if stand == Stand::Firm {
                assert!(world.crowd.set_firm(id, true));
            }
            if let Stand::Sides(side, _) = stand {
                assert!(world.crowd.set_side(id, side));
            }
        }
        for (start, goal) in case.walkers(r) {
            let id = world.add(sort.limits, from_middle(start), 1);
            if let Stand::Sides(_, side) = stand {
                assert!(world.crowd.set_side(id, side));
            }
            let goal = from_middle(goal);
            world.send(id, goal);
            world.walkers.push(Walker {
                id,
                goal,
                first: None,
                arrived: None,
                new_routes: 0,
            });
        }
        world
    }

    fn add(&mut self, limits: Kinematics, at: Point, weight: u16) -> AgentId {
        let spec = AgentSpec {
            layer: 0,
            limits,
            weight,
        };
        let id = self.crowd.add(spec, standing(&self.mesh, at), Angle::ZERO);
        self.ids.push(id);
        id
    }

    /// Sends a unit from where it is, as a game does, and checks the route.
    fn send(&mut self, id: AgentId, goal: Point) {
        let from = self.place(id);
        let path = self.mesh.find_path_toward(from, goal, 3000).unwrap();
        if self.case.round() {
            check_route(&self.mesh, &path, from, goal);
        } else {
            check_path(&self.mesh, &path, from, goal);
        }
        assert!(self.crowd.set_route(id, Follow::new(path)));
    }

    fn place(&self, id: AgentId) -> Point {
        self.crowd.agent(id).unwrap().at.point
    }

    pub(super) fn places(&self) -> Vec<Point> {
        self.ids.iter().map(|&id| self.place(id)).collect()
    }

    pub(super) fn step(&mut self) {
        let mut events = std::mem::take(&mut self.events);
        self.crowd.tick(&[&self.mesh], &mut events);
        for &event in &events {
            let (Event::Arrived(id) | Event::Stalled(id) | Event::NeedsRoute(id)) = event else {
                continue;
            };
            let replans = self.case.replans();
            let walker = self
                .walkers
                .iter_mut()
                .find(|walker| walker.id == id)
                .expect("only walkers have routes");
            walker.first.get_or_insert(event);
            if let Event::Arrived(_) = event {
                walker.arrived = Some(self.ticks);
            } else if walker.new_routes < replans {
                walker.new_routes += 1;
                let goal = walker.goal;
                self.send(id, goal);
            }
        }
        self.events = events;
        self.ticks += 1;
        for (&id, &post) in self.ids.iter().zip(&self.posts) {
            self.off = self.off.max(dist(self.place(id), post));
        }
        let places = self.places();
        let (posts, walkers) = places.split_at(self.posts.len());
        let together = 2 * i64::from(self.radius);
        self.inside = 0;
        for &post in posts {
            for &walker in walkers {
                if dist_sq(post, walker) < together * together {
                    self.inside = self.inside.max(together - dist(post, walker));
                }
            }
        }
        self.deepest = self.deepest.max(self.inside);
    }

    pub(super) fn run(&mut self) {
        for _ in 0..self.case.ticks() {
            self.step();
        }
    }

    /// How many walkers have arrived, as they are now.
    fn arrived(&self) -> usize {
        self.walkers
            .iter()
            .filter(|walker| self.crowd.agent(walker.id).unwrap().status == Some(Status::Arrived))
            .count()
    }
}

/// Runs `case` with the units that stand told to stand firm, and beside it,
/// tick for tick, with them not told and of weight 100. Every unit must be in
/// the same place in both at every tick. Returns the run of the firm ones.
fn run_beside_heavy(sort: Sort, case: Case) -> World {
    let mut firm = World::new(sort, case, Stand::Firm, ORIGIN);
    let mut heavy = World::new(sort, case, Stand::Heavy, ORIGIN);
    for tick in 0..case.ticks() {
        firm.step();
        heavy.step();
        let (a, b) = (firm.places(), heavy.places());
        if let Some(k) = (0..a.len()).find(|&k| a[k] != b[k]) {
            panic!(
                "{}: at tick {tick} unit {k} is at {:?} beside firm units and at {:?} beside \
                 heavy ones, {} mm apart",
                sort.name(case),
                a[k],
                b[k],
                dist(a[k], b[k])
            );
        }
    }
    firm
}

#[test]
fn a_unit_gets_past_a_firm_one_which_does_not_move() {
    let new_routes = on_threads(every_sort(&[0, 1, 2, 3]), |(sort, k)| {
        let mut without = World::new(sort, Case::Pass { k, replans: 0 }, Stand::Plain, ORIGIN);
        without.run();
        let once = run_beside_heavy(sort, Case::Pass { k, replans: 0 });
        let case = Case::Pass { k, replans: 5 };
        let again = run_beside_heavy(sort, case);
        let name = sort.name(case);
        assert_eq!((once.off, again.off), (0, 0), "{name}: the firm unit moved");
        assert_eq!(again.arrived(), 1, "{name}: the passer did not arrive");
        let passer = &again.walkers[0];
        assert!(
            passer.new_routes <= 1,
            "{name}: {} new routes",
            passer.new_routes
        );
        if passer.new_routes == 0 {
            // Measured at the most: 758 ticks against 687, 10.3 % later.
            let firm = passer.arrived.unwrap();
            let plain = without.walkers[0].arrived.unwrap();
            assert!(
                100 * firm <= 111 * plain,
                "{name}: arrived at tick {firm}, and at tick {plain} with no rule"
            );
        }
        passer.new_routes
    });
    // Measured: one case of the 24 needs a new route, the 2 m unit that slows
    // for its turns, sent dead centre, which arrives at tick 523.
    let none = new_routes.iter().filter(|&&new| new == 0).count();
    assert!(none >= 23, "new routes by case: {new_routes:?}");
}

#[test]
fn a_unit_sent_where_a_firm_one_stands_stops_beside_it() {
    on_threads(every_sort(&[0, 1, 2, 3, 4]), |(sort, k)| {
        let case = Case::GoalTaken { k };
        let world = run_beside_heavy(sort, case);
        let name = sort.name(case);
        assert_eq!(world.off, 0, "{name}: the firm unit moved");
        let walker = &world.walkers[0];
        let view = world.crowd.agent(walker.id).unwrap();
        if k >= 2 {
            // Its goal is 2 r or more from the firm unit's centre, so there is
            // room for it there.
            assert_eq!(view.status, Some(Status::Arrived), "{name}");
        } else {
            assert_eq!(walker.first, Some(Event::Stalled(walker.id)), "{name}");
            assert_eq!(
                (view.status, view.speed),
                (Some(Status::Stalled), 0),
                "{name}"
            );
            let together = 2 * i64::from(sort.limits.radius);
            let apart = dist(view.at.point, world.posts[0]);
            assert!(
                dist_sq(view.at.point, world.posts[0]) >= together * together,
                "{name}: {apart} mm from the firm unit's centre"
            );
        }
    });
}

#[test]
fn units_get_through_a_line_and_a_block_of_firm_ones_which_do_not_move() {
    let cases: Vec<Case> = [false, true]
        .into_iter()
        .flat_map(|round| {
            let lines = [1, 3, 6].map(|gap| Case::Line { gap, round });
            let blocks = [1, 3].map(|gap| Case::Block { gap, round });
            lines.into_iter().chain(blocks)
        })
        .collect();
    let ran = on_threads(every_sort(&cases), |(sort, case)| {
        let world = run_beside_heavy(sort, case);
        let name = sort.name(case);
        assert_eq!(world.off, 0, "{name}: a firm unit moved");
        // A firm unit is not a wall, but once the walkers are at rest none is
        // left inside one (measured: 1 mm at the most).
        assert!(
            world.inside <= 1,
            "{name}: {} mm inside at the end",
            world.inside
        );
        (case, world.arrived(), world.walkers.len(), world.deepest)
    });
    // How many walkers there were, how many arrived, and the most that one was
    // inside a firm unit, of the cases that `of` takes.
    let count = |of: fn(Case) -> bool| {
        ran.iter()
            .filter(|&&(case, ..)| of(case))
            .fold((0, 0, 0), |(arrived, all, deepest), &(_, a, n, d)| {
                (arrived + a, all + n, deepest.max(d))
            })
    };
    // The floors and the ceilings are what was measured: the README gives
    // these figures.
    for (round, line, block, deep) in [(false, 407, 265, 1956), (true, 427, 290, 768)] {
        let lines: fn(Case) -> bool = if round {
            |case| matches!(case, Case::Line { round: true, .. })
        } else {
            |case| matches!(case, Case::Line { round: false, .. })
        };
        let blocks: fn(Case) -> bool = if round {
            |case| matches!(case, Case::Block { round: true, .. })
        } else {
            |case| matches!(case, Case::Block { round: false, .. })
        };
        let (arrived, all, deep_in_lines) = count(lines);
        assert_eq!(all, 432);
        assert!(
            arrived >= line,
            "round {round}: {arrived} of {all} passed the line"
        );
        let (arrived, all, deep_in_blocks) = count(blocks);
        assert_eq!(all, 300);
        assert!(
            arrived >= block,
            "round {round}: {arrived} of {all} passed the block"
        );
        let deepest = deep_in_lines.max(deep_in_blocks);
        assert!(
            deepest <= deep,
            "round {round}: a walker was {deepest} mm inside a firm unit"
        );
    }
}

// ------------------------------------------------------ hold and release

/// Open ground 40 by 20 m for units 1 m across.
pub(super) fn ground() -> NavMesh {
    Map::open(40, 20)
        .terrain()
        .generate(&Layer::new(500, 250))
        .unwrap()
}

pub(super) fn add(crowd: &mut Crowd, mesh: &NavMesh, at: Point, weight: u16) -> AgentId {
    let spec = AgentSpec {
        layer: 0,
        limits: typical_limits(),
        weight,
    };
    crowd.add(spec, standing(mesh, at), Angle::ZERO)
}

/// Sends `unit` to `goal` by a route from where it is.
pub(super) fn send(crowd: &mut Crowd, mesh: &NavMesh, unit: AgentId, goal: Point) {
    let from = crowd.agent(unit).unwrap().at.point;
    let path = mesh.find_path_toward(from, goal, 3000).unwrap();
    check_path(mesh, &path, from, goal);
    assert!(crowd.set_route(unit, Follow::new(path)));
}

pub(super) fn place(crowd: &Crowd, unit: AgentId) -> Point {
    crowd.agent(unit).unwrap().at.point
}

/// Runs `ticks` ticks and says where `unit` was at the end of each.
fn trace(crowd: &mut Crowd, mesh: &NavMesh, unit: AgentId, ticks: usize) -> Vec<Point> {
    let mut events = Vec::new();
    (0..ticks)
        .map(|_| {
            crowd.tick(&[mesh], &mut events);
            place(crowd, unit)
        })
        .collect()
}

/// Where the unit that is passed stands, and has its home.
pub(super) const HOME: Point = Point::new(20_000, 10_000);

/// A unit at rest at `HOME`, and a walker sent through it from the left, as in
/// `homing`.
pub(super) fn passed(mesh: &NavMesh) -> (Crowd, AgentId) {
    let mut crowd = Crowd::new(CrowdSettings::default());
    let unit = add(&mut crowd, mesh, HOME, 1);
    let walker = add(&mut crowd, mesh, p(6000, 10_000), 1);
    send(&mut crowd, mesh, walker, p(36_000, 10_000));
    (crowd, unit)
}

/// The run of `passed` with nothing told: where the unit is at the end of each
/// tick, and the last tick at which it stands off its place before it goes
/// back.
fn left_alone(mesh: &NavMesh) -> (Vec<Point>, usize) {
    let (mut crowd, unit) = passed(mesh);
    let places = trace(&mut crowd, mesh, unit, 600);
    let far = (0..places.len())
        .max_by_key(|&t| dist_sq(places[t], HOME))
        .unwrap();
    let back = (far..places.len())
        .find(|&t| dist(places[t], HOME) <= 100)
        .expect("it gets home");
    let stood = (1..back)
        .rev()
        .find(|&t| places[t] == places[t - 1])
        .expect("it stands before it goes");
    (places, stood)
}

#[test]
fn a_unit_told_to_stand_firm_off_its_place_stays_there_until_it_is_released() {
    let mesh = ground();
    let (plain, stood) = left_alone(&mesh);
    let off = dist(plain[stood], HOME);
    assert!(off > 1000, "{off} mm off at tick {stood}");

    // The same run up to the last tick at which the unit stands off its place,
    // and there it is told to stand firm.
    let (mut crowd, unit) = passed(&mesh);
    let before = trace(&mut crowd, &mesh, unit, stood + 1);
    assert_eq!(before, plain[..=stood]);
    assert!(crowd.set_firm(unit, true));
    let mut events = Vec::new();
    for tick in 0..400 {
        crowd.tick(&[&mesh], &mut events);
        assert_eq!(place(&crowd, unit), plain[stood], "tick {tick}");
        assert_eq!(crowd.home(unit), Some(HOME), "tick {tick}");
    }

    // Released, it waits to be quiet and goes home, step for step as the unit
    // that was never told to stand does.
    assert!(crowd.set_firm(unit, false));
    let after = trace(&mut crowd, &mesh, unit, 300);
    let goes = after
        .iter()
        .position(|&at| at != plain[stood])
        .expect("it goes home");
    let steps = after.len() - goes;
    assert_eq!(after[goes..], plain[stood + 1..stood + 1 + steps]);
    let last = dist(after[after.len() - 1], HOME);
    assert!(last <= 100, "{last} mm from home");
    assert_eq!(crowd.home(unit), Some(HOME));
}

#[test]
fn a_unit_told_to_stand_firm_on_its_way_home_stops_and_keeps_its_home() {
    let mesh = ground();
    let (plain, stood) = left_alone(&mesh);
    // Ten ticks after it set off for home.
    let (mut crowd, unit) = passed(&mesh);
    let before = trace(&mut crowd, &mesh, unit, stood + 11);
    assert_eq!(before, plain[..=stood + 10]);
    assert!(before[stood + 10] != before[stood + 9]);
    assert!(crowd.set_firm(unit, true));
    // It brakes to a halt, and stays.
    let braking = trace(&mut crowd, &mesh, unit, 20);
    let held = braking[19];
    assert!(dist(held, HOME) > 300, "{held:?}");
    assert_eq!(braking[10], held);
    assert!(
        trace(&mut crowd, &mesh, unit, 400)
            .iter()
            .all(|&at| at == held)
    );
    assert_eq!(crowd.home(unit), Some(HOME));
}

#[test]
fn a_firm_unit_that_is_sent_goes_and_stands_firm_again_where_it_arrives() {
    // Two units meet nearly head on: one that goes right, told to stand firm
    // or not, and one that goes left.
    let mesh = ground();
    let start = p(10_000, 10_000);
    let run = |firm: bool| {
        let mut crowd = Crowd::new(CrowdSettings::default());
        let unit = add(&mut crowd, &mesh, start, 1);
        let other = add(&mut crowd, &mesh, p(30_000, 10_400), 1);
        assert!(crowd.set_firm(unit, firm));
        send(&mut crowd, &mesh, unit, p(30_000, 10_000));
        send(&mut crowd, &mesh, other, p(10_000, 10_400));
        let mut events = Vec::new();
        let mut places = Vec::new();
        while !events.contains(&Event::Arrived(unit)) {
            assert!(places.len() < 300, "it does not arrive");
            crowd.tick(&[&mesh], &mut events);
            places.push((place(&crowd, unit), place(&crowd, other)));
        }
        (crowd, unit, other, places)
    };
    let (mut firm, unit, other, on_the_way) = run(true);
    let (mut plain, _, _, way_of_plain) = run(false);
    // On the way it is as any unit: it goes, it gives way, and every place of
    // both units is as with nothing told.
    assert_eq!(on_the_way, way_of_plain);
    assert!(on_the_way.iter().any(|&(at, _)| at.y != start.y));

    // Arrived, it stands firm: a walker that is then sent through it does not
    // move it, where it moves the unit that was not told.
    let pass = |crowd: &mut Crowd| {
        trace(crowd, &mesh, unit, 200);
        let at = place(crowd, unit);
        send(crowd, &mesh, other, p(38_000, at.y));
        let places = trace(crowd, &mesh, unit, 300);
        let past = place(crowd, other).x;
        assert!(past > at.x, "the walker is not past: {past}");
        places.iter().map(|&q| dist(q, at)).max().unwrap()
    };
    assert_eq!(pass(&mut firm), 0);
    let moved = pass(&mut plain);
    assert!(moved > 500, "{moved} mm");
}

#[test]
fn only_a_unit_in_the_crowd_can_be_told_to_stand_firm() {
    let mesh = ground();
    let mut crowd = Crowd::new(CrowdSettings::default());
    let unit = add(&mut crowd, &mesh, p(10_000, 10_000), 1);
    assert!(!crowd.is_firm(unit));
    assert!(crowd.set_firm(unit, true));
    assert!(crowd.is_firm(unit));
    // It stays set whatever else the game does with the unit.
    send(&mut crowd, &mesh, unit, p(20_000, 10_000));
    assert!(crowd.is_firm(unit));
    assert!(crowd.stop(unit));
    assert!(crowd.is_firm(unit));
    assert!(crowd.place(unit, standing(&mesh, p(30_000, 4000))));
    assert!(crowd.is_firm(unit));
    assert!(crowd.set_firm(unit, false));
    assert!(!crowd.is_firm(unit));
    assert!(crowd.set_firm(unit, true));
    assert!(crowd.remove(unit));
    assert!(!crowd.set_firm(unit, true));
    assert!(!crowd.is_firm(unit));
}

// ------------------------------------------------------------ among its own

/// Two units 1 m across told to stand firm, `b` 600 mm east of `a` and so
/// 400 mm into it, `b` added `later` ticks after `a`. Says how far each moved
/// in the 100 ticks after `b` was added, and how far apart they ended.
fn overlapping(weights: (u16, u16), later: usize) -> (i64, i64, i64) {
    let mesh = ground();
    let mut crowd = Crowd::new(CrowdSettings::default());
    let (from_a, from_b) = (p(20_000, 10_000), p(20_600, 10_000));
    let a = add(&mut crowd, &mesh, from_a, weights.0);
    assert!(crowd.set_firm(a, true));
    trace(&mut crowd, &mesh, a, later);
    let b = add(&mut crowd, &mesh, from_b, weights.1);
    assert!(crowd.set_firm(b, true));
    trace(&mut crowd, &mesh, a, 100);
    let (at_a, at_b) = (place(&crowd, a), place(&crowd, b));
    (dist(at_a, from_a), dist(at_b, from_b), dist(at_a, at_b))
}

#[test]
fn two_firm_units_that_overlap_come_apart_and_share_the_push_when_both_are_new() {
    // At rest as long: they share it by weight, as other units do.
    let (a, b, apart) = overlapping((1, 1), 0);
    assert!(apart >= 999, "{apart} mm apart");
    assert!(a > 150 && (a - b).abs() <= 1, "{a} and {b} mm");
    let (heavy, light, apart) = overlapping((3, 1), 0);
    assert!(apart >= 999, "{apart} mm apart");
    assert!(heavy > 0 && light >= 2 * heavy, "{heavy} and {light} mm");
}

#[test]
fn of_two_firm_units_that_overlap_the_one_longer_at_rest_holds() {
    // The one that was there takes none of the push, whatever the weights.
    for weights in [(1, 1), (1, 100)] {
        let (old, new, apart) = overlapping(weights, 10);
        assert_eq!(old, 0, "weights {weights:?}");
        assert!(new >= 399, "weights {weights:?}: {new} mm");
        assert!(apart >= 999, "weights {weights:?}: {apart} mm apart");
    }
}

/// The middle of the pocket: unit 0's spot.
const HEART: Point = Point::new(20_000, 10_000);

/// The spots of the pocket of `groups`, a lattice 3 across and 1100 mm apart,
/// as steps from `HEART`: the middle's first, and then the others row by row.
const STEPS: [(i32, i32); 9] = [
    (0, 0),
    (-1, -1),
    (0, -1),
    (1, -1),
    (-1, 0),
    (1, 0),
    (-1, 1),
    (0, 1),
    (1, 1),
];

/// What `pocket` saw of each unit.
struct Pocket {
    /// Every change of a unit's spot: the unit, the tick and the new spot.
    changes: Vec<(usize, u64, Point)>,
    /// The most each unit was from its spot's first place.
    off: [i64; 9],
    /// Whether unit 0 reported `Stalled`.
    stalled: bool,
}

/// The pocket of `groups`: the units are 1 m across, units 1 to 8 are on
/// their spots and unit 0, whose spot is the middle, is 6 m below it, so that
/// it finds the middle closed in. All are sent as one group, with
/// `spot_swap_after` 20, and the units `firm` are told to stand firm.
fn pocket(firm: &[usize]) -> Pocket {
    let mesh = ground();
    let mut settings = CrowdSettings {
        spot_swap_after: 20,
        ..CrowdSettings::default()
    };
    settings.follow.corner_reach = 3500;
    let mut crowd = Crowd::new(settings);
    let spots: Vec<Point> = STEPS
        .iter()
        .map(|&(x, y)| p(HEART.x + 1100 * x, HEART.y + 1100 * y))
        .collect();
    let mut starts = spots.clone();
    starts[0] = p(20_000, 4000);
    let ids: Vec<AgentId> = starts
        .iter()
        .map(|&at| add(&mut crowd, &mesh, at, 1))
        .collect();
    let route = mesh.find_path_toward(starts[0], HEART, 500).unwrap();
    let places: Vec<Location> = spots.iter().map(|&spot| standing(&mesh, spot)).collect();
    crowd.move_group(&[&mesh], &ids, route, &places).unwrap();
    for &k in firm {
        assert!(crowd.set_firm(ids[k], true));
    }
    let mut seen = Pocket {
        changes: Vec::new(),
        off: [0; 9],
        stalled: false,
    };
    let mut events = Vec::new();
    for _ in 0..600 {
        let held: Vec<Option<Location>> = ids.iter().map(|&id| crowd.spot(id)).collect();
        crowd.tick(&[&mesh], &mut events);
        seen.stalled |= events.contains(&Event::Stalled(ids[0]));
        for (k, &id) in ids.iter().enumerate() {
            let now = crowd.spot(id);
            if now != held[k]
                && let Some(spot) = now
            {
                seen.changes.push((k, crowd.tick_count(), spot.point));
            }
            seen.off[k] = seen.off[k].max(dist(place(&crowd, id), spots[k]));
        }
    }
    seen
}

#[test]
fn a_mate_that_stands_firm_is_not_taken_for_a_swap_of_spots() {
    // With nothing told, unit 0 swaps with unit 2, below the middle, at tick
    // 53 (see `groups`), and unit 2 is pushed about.
    let below = p(HEART.x, HEART.y - 1100);
    let plain = pocket(&[]);
    assert_eq!(plain.changes, [(0, 53, below), (2, 53, HEART)]);
    assert!(plain.off[2] > 300);

    // Told to stand firm, unit 2 keeps its spot and its place.
    let one = pocket(&[2]);
    assert!(
        one.changes
            .iter()
            .all(|&(k, _, spot)| k != 2 && spot != below),
        "{:?}",
        one.changes
    );
    assert_eq!(one.off[2], 0);

    // With all eight told there is no mate, and unit 0 cannot get in: nobody
    // changes spot, none of the eight is moved, and unit 0 reports `Stalled`.
    let all = pocket(&[1, 2, 3, 4, 5, 6, 7, 8]);
    assert!(all.changes.is_empty(), "{:?}", all.changes);
    assert_eq!(all.off[1..], [0; 8]);
    assert!(all.stalled);
}

#[test]
fn a_firm_unit_that_is_put_on_another_is_the_newcomer_there() {
    // Two firm units stand apart, and the one that has been at rest longer is
    // put 400 mm into the other. It is new to the place, so it takes the whole
    // of the push, and the one that was there is not moved.
    let mesh = ground();
    let mut crowd = Crowd::new(CrowdSettings::default());
    let (from_a, from_b) = (p(10_000, 10_000), p(20_600, 10_000));
    let a = add(&mut crowd, &mesh, from_a, 1);
    assert!(crowd.set_firm(a, true));
    trace(&mut crowd, &mesh, a, 10);
    let b = add(&mut crowd, &mesh, from_b, 1);
    assert!(crowd.set_firm(b, true));
    trace(&mut crowd, &mesh, a, 10);
    let put = p(20_000, 10_000);
    assert!(crowd.place(a, standing(&mesh, put)));
    trace(&mut crowd, &mesh, a, 100);
    let (at_a, at_b) = (place(&crowd, a), place(&crowd, b));
    assert_eq!(at_b, from_b);
    assert!(dist(at_a, put) >= 399, "{at_a:?}");
    assert!(dist(at_a, at_b) >= 999, "{at_a:?} {at_b:?}");
}

// ------------------------------------------------------------ same twice

#[test]
fn firm_units_leave_a_run_the_same_twice_and_on_ground_that_is_moved() {
    let offset = p(-123_457, 98_761);
    let [
        small_slowing,
        small_driving,
        middle_slowing,
        _,
        large_slowing,
        large_driving,
    ] = sorts()[..]
    else {
        panic!("six sorts");
    };
    let cases = [
        (middle_slowing, Case::Pass { k: 0, replans: 5 }),
        (
            small_driving,
            Case::Line {
                gap: 1,
                round: false,
            },
        ),
        (
            large_slowing,
            Case::Block {
                gap: 1,
                round: true,
            },
        ),
        (
            large_driving,
            Case::Line {
                gap: 1,
                round: true,
            },
        ),
        (small_slowing, Case::GoalTaken { k: 1 }),
    ];
    on_threads(cases, |(sort, case)| {
        let run = |origin: Point| {
            let mut world = World::new(sort, case, Stand::Firm, origin);
            (0..case.ticks())
                .map(|_| {
                    world.step();
                    world.places()
                })
                .collect::<Vec<_>>()
        };
        let first = run(ORIGIN);
        let differs = |other: &[Vec<Point>]| first.iter().zip(other).position(|(a, b)| a != b);
        assert_eq!(differs(&run(ORIGIN)), None, "{}: twice", sort.name(case));
        let back: Vec<Vec<Point>> = run(offset)
            .iter()
            .map(|places| {
                places
                    .iter()
                    .map(|q| p(q.x - offset.x, q.y - offset.y))
                    .collect()
            })
            .collect();
        assert_eq!(differs(&back), None, "{}: moved", sort.name(case));
    });
}
