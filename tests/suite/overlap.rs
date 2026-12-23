//! Counts of how far units stood inside each other over a run, for the tests
//! that hold driving units beside slowing ones. The one worst overlap of a run
//! swings too much from map to map to compare two ways of moving, so the pairs
//! that stayed inside each other are counted too.

use super::support::*;

/// The ticks running that an overlap has to last to be held.
const HELD: usize = 11;

/// What [`Overlaps`] counted. The overlap of a pair of units in a tick is the
/// sum of their radii less the distance between their centres. What the pair
/// held is the most that its overlap never fell below for 11 ticks running.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Tally {
    /// The most that any pair held, in millimetres.
    pub worst: f64,
    /// Pairs that held 50 mm or more.
    pub pairs50: usize,
    /// Pairs that held 100 mm or more.
    pub pairs100: usize,
    /// Ticks of a pair with an overlap of 100 mm or more, held or not. One
    /// pair that stays stuck can make up most of them.
    pub deep_ticks: usize,
}

impl Tally {
    /// Adds what was counted in another run.
    pub fn add(&mut self, other: Tally) {
        self.worst = self.worst.max(other.worst);
        self.pairs50 += other.pairs50;
        self.pairs100 += other.pairs100;
        self.deep_ticks += other.deep_ticks;
    }
}

/// What is kept of one pair of units.
struct Pair {
    /// The places of the two in the list of radii.
    units: (usize, usize),
    /// Their radii together, in micrometres.
    radii: f64,
    /// The overlap in the last [`HELD`] ticks, in micrometres.
    last: [f64; HELD],
    /// What the pair held, in micrometres: nothing if it never overlapped.
    held: f64,
    deep_ticks: usize,
}

/// The overlaps of a crowd, fed a tick at a time.
pub struct Overlaps {
    units: usize,
    pairs: Vec<Pair>,
    /// The first tick that is counted.
    first: usize,
    /// The ticks fed so far.
    fed: usize,
}

impl Overlaps {
    /// Counts units of these radii, in millimetres.
    pub fn new(radii: &[Coord]) -> Self {
        Self::from_tick(radii, 0)
    }

    /// [`new`](Overlaps::new), counting from tick `first` on. Ticks are
    /// numbered from 0 as they are fed, and nothing of those before `first`
    /// is counted.
    pub fn from_tick(radii: &[Coord], first: usize) -> Self {
        let pairs = (0..radii.len())
            .flat_map(|a| (a + 1..radii.len()).map(move |b| (a, b)))
            .map(|(a, b)| Pair {
                units: (a, b),
                radii: f64::from(radii[a] + radii[b]) * 1000.0,
                last: [0.0; HELD],
                held: 0.0,
                deep_ticks: 0,
            })
            .collect();
        Self {
            units: radii.len(),
            pairs,
            first,
            fed: 0,
        }
    }

    /// The overlaps of every tick a scenario has run, with its units in their
    /// places in [`Scenario::units`].
    pub fn of(run: &Scenario) -> Self {
        let radii: Vec<Coord> = run.units.iter().map(|unit| unit.limits.radius).collect();
        let mut overlaps = Self::new(&radii);
        for seen in &run.trace {
            overlaps.tick(seen.iter().map(|unit| unit.at.point));
        }
        overlaps
    }

    /// One tick: where each unit is at the end of it, in the order of the
    /// radii.
    pub fn tick(&mut self, places: impl IntoIterator<Item = Point>) {
        let places: Vec<Point> = places.into_iter().collect();
        assert_eq!(places.len(), self.units, "a place for every unit");
        let tick = self.fed;
        self.fed += 1;
        let Some(counted) = tick.checked_sub(self.first) else {
            return;
        };
        for pair in &mut self.pairs {
            let (a, b) = (places[pair.units.0], places[pair.units.1]);
            let apart = ((i64::from(a.x) - i64::from(b.x)) * 1000) as f64;
            let across = ((i64::from(a.y) - i64::from(b.y)) * 1000) as f64;
            let overlap = pair.radii - apart.hypot(across);
            pair.last[counted % HELD] = overlap;
            if overlap / 1000.0 >= 100.0 {
                pair.deep_ticks += 1;
            }
            // The 11 ticks that end here hold no more than this tick's
            // overlap, so only a deeper one can raise what the pair held.
            if overlap > pair.held && counted + 1 >= HELD {
                let least = pair.last.iter().copied().fold(f64::INFINITY, f64::min);
                pair.held = pair.held.max(least);
            }
        }
    }

    /// The counts over all pairs.
    pub fn tally(&self) -> Tally {
        self.tally_of(|_, _| true)
    }

    /// The counts over the pairs that `counted` takes, which is asked by the
    /// places of the two units in the list of radii.
    pub fn tally_of(&self, counted: impl Fn(usize, usize) -> bool) -> Tally {
        let mut tally = Tally::default();
        for pair in &self.pairs {
            if !counted(pair.units.0, pair.units.1) {
                continue;
            }
            let held = pair.held / 1000.0;
            tally.worst = tally.worst.max(held);
            tally.pairs50 += usize::from(held >= 50.0);
            tally.pairs100 += usize::from(held >= 100.0);
            tally.deep_ticks += pair.deep_ticks;
        }
        tally
    }
}

#[test]
fn a_pair_holds_the_least_it_overlapped_in_11_ticks_running() {
    // Two units of 500 mm, so they overlap by 1000 mm less the distance of
    // their centres, and a third that only the second comes near.
    let mut overlaps = Overlaps::new(&[500, 500, 500]);
    let at = |second: i32| [p(0, 0), p(second, 0), p(second, 5_000)];
    let counts = |worst, pairs50, pairs100, deep_ticks| Tally {
        worst,
        pairs50,
        pairs100,
        deep_ticks,
    };
    // 150 mm deep for 10 ticks is held by no pair yet.
    for _ in 0..10 {
        overlaps.tick(at(850));
    }
    assert_eq!(overlaps.tally(), counts(0.0, 0, 0, 10));
    // The eleventh, 60 mm deep, is what the pair held.
    overlaps.tick(at(940));
    assert_eq!(overlaps.tally(), counts(60.0, 1, 0, 10));
    // Ten ticks at 100 mm and the run of 11 still has the 60 mm one in it;
    // one more and it has not.
    for _ in 0..10 {
        overlaps.tick(at(900));
    }
    assert_eq!(overlaps.tally(), counts(60.0, 1, 0, 20));
    overlaps.tick(at(900));
    assert_eq!(overlaps.tally(), counts(100.0, 1, 1, 21));
    // Units that part keep what they held.
    overlaps.tick(at(2_000));
    assert_eq!(overlaps.tally(), counts(100.0, 1, 1, 21));
    // A tally of some pairs only.
    assert_eq!(overlaps.tally_of(|a, _| a == 0), counts(100.0, 1, 1, 21));
    assert_eq!(overlaps.tally_of(|a, _| a == 1), counts(0.0, 0, 0, 0));
}

#[test]
fn ticks_before_the_first_counted_one_are_left_out() {
    let mut overlaps = Overlaps::from_tick(&[500, 500], 5);
    let at = |second: i32| [p(0, 0), p(second, 0)];
    // Deep from the start, but only ticks 5 to 14 count: 10 of them.
    for _ in 0..15 {
        overlaps.tick(at(800));
    }
    let tally = overlaps.tally();
    assert_eq!((tally.worst, tally.deep_ticks), (0.0, 10));
    overlaps.tick(at(800));
    let tally = overlaps.tally();
    assert_eq!((tally.worst, tally.deep_ticks), (200.0, 11));
}
