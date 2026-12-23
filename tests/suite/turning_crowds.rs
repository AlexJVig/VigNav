//! The five random crowd runs of `random`, with every unit driving through its
//! turns, beside the same runs with every unit slowing for them.
//!
//! Each run is 12 maps with 40 units on each, run three times: with
//! `Turning::Slowing`, and with `Turning::Driving` with a pivot of a half turn
//! and of a quarter turn. The maps are run on threads, and a run is measured
//! once however many tests ask for it.

use std::sync::OnceLock;

use super::overlap::{Overlaps, Tally};
use super::random::cross_random_maps_turning;
use super::support::*;

/// How the units of a run turn, in the order of [`measured`].
const TURNINGS: [Turning; 3] = [
    Turning::Slowing,
    Turning::Driving { pivot: Angle::HALF },
    Turning::Driving {
        pivot: Angle::QUARTER,
    },
];

/// One of the crowd runs of `random`.
struct Run {
    radius: Coord,
    /// Whether the maps are mazes, with 9 to 20 per cent of the ground
    /// blocked, or open ground.
    mazes: bool,
    /// How many times a unit that reports is sent again.
    replans: u32,
    ticks: u32,
    /// The bar of the run in `random`: what no two units stay overlapped by
    /// for 11 ticks running, in millimetres.
    bar: f64,
}

const RUNS: [Run; 5] = [
    Run {
        radius: 500,
        mazes: false,
        replans: 0,
        ticks: 600,
        bar: 20.0,
    },
    Run {
        radius: 500,
        mazes: false,
        replans: 5,
        ticks: 600,
        bar: 50.0,
    },
    Run {
        radius: 500,
        mazes: true,
        replans: 0,
        ticks: 700,
        bar: 100.0,
    },
    Run {
        radius: 500,
        mazes: true,
        replans: 5,
        ticks: 600,
        bar: 150.0,
    },
    Run {
        radius: 250,
        mazes: true,
        replans: 5,
        ticks: 600,
        bar: 100.0,
    },
];

/// What came of one run with one way of turning.
#[derive(Clone, Copy, Debug, Default)]
struct Outcome {
    arrived: usize,
    /// Routes given again after `Stalled` or `NeedsRoute`.
    new_routes: usize,
    overlaps: Tally,
}

impl Outcome {
    fn add(mut self, other: &Outcome) -> Outcome {
        self.arrived += other.arrived;
        self.new_routes += other.new_routes;
        self.overlaps.add(other.overlaps);
        self
    }
}

/// The crowd of `run` on the map of `seed`, run to its end with every check of
/// a [`Scenario`].
fn crowd(run: &Run, seed: u64, turning: Turning) -> (Outcome, Scenario) {
    let mut over = None;
    let crossing = cross_random_maps_turning(
        run.radius,
        |seed| if run.mazes { 8 + seed as usize } else { 0 },
        run.replans,
        run.ticks,
        turning,
        seed..=seed,
        &mut |scenario| over = Some(scenario),
    );
    let scenario = over.expect("one map is run");
    let overlaps = Overlaps::of(&scenario).tally();
    // The worst is what `random` holds its own bars against.
    assert_eq!(overlaps.worst, crossing.sustained);
    let outcome = Outcome {
        arrived: crossing.arrived,
        new_routes: crossing.replanned,
        overlaps,
    };
    (outcome, scenario)
}

/// What `run` gives for each of `cases`, each on a thread of its own, in the
/// order of `cases` whichever thread ends first.
fn on_threads<C: Send, R: Send>(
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

/// Run `number` of [`RUNS`] over its 12 maps, for each of [`TURNINGS`].
fn measured(number: usize) -> [Outcome; 3] {
    static MEASURED: [OnceLock<[Outcome; 3]>; 5] = [const { OnceLock::new() }; 5];
    *MEASURED[number].get_or_init(|| {
        let cases = TURNINGS
            .into_iter()
            .flat_map(|turning| (1..=12_u64).map(move |seed| (turning, seed)));
        let outcomes = on_threads(cases, |(turning, seed)| {
            crowd(&RUNS[number], seed, turning).0
        });
        std::array::from_fn(|turning| {
            outcomes[12 * turning..12 * (turning + 1)]
                .iter()
                .fold(Outcome::default(), Outcome::add)
        })
    })
}

/// Holds run `number` to its bar: units with a pivot of a half turn stay
/// under the bar that `random` has for slowing units, and so do units with a
/// pivot of a quarter turn on open ground; in the mazes those stay under 150
/// mm.
fn kept_apart(number: usize) {
    let run = &RUNS[number];
    let [_, half, quarter] = measured(number);
    let most = if run.mazes { 150.0 } else { run.bar };
    assert!(
        half.overlaps.worst < run.bar,
        "a pivot of a half turn: {half:?}"
    );
    assert!(
        quarter.overlaps.worst < most,
        "a pivot of a quarter turn: {quarter:?}"
    );
}

#[test]
fn driving_units_that_cross_open_ground_in_crowds_keep_out_of_each_other() {
    // The most that two units stay overlapped for 11 ticks running: 10 mm
    // for slowing units, 5 mm with a pivot of a half turn and 4 mm with a
    // pivot of a quarter turn, under a bar of 20 mm.
    kept_apart(0);
}

#[test]
fn driving_units_sent_again_when_stalled_on_open_ground_keep_out_of_each_other() {
    // 7 mm for slowing units, 5 mm with a half turn and 6 mm with a quarter
    // turn, under a bar of 50 mm.
    kept_apart(1);
}

#[test]
fn driving_units_that_cross_mazes_in_crowds_keep_within_the_bar_of_slowing_ones() {
    // 60 mm for slowing units, 71 mm with a half turn (bar 100 mm) and 95 mm
    // with a quarter turn (bar 150 mm).
    kept_apart(2);
}

#[test]
fn driving_units_one_gap_wide_sent_again_in_mazes_keep_within_the_bar_of_slowing_ones() {
    // 60 mm for slowing units, 71 mm with a half turn and 26 mm with a
    // quarter turn, under a bar of 150 mm.
    kept_apart(3);
}

#[test]
fn driving_units_half_a_gap_wide_sent_again_in_mazes_keep_within_the_bar_of_slowing_ones() {
    // 73 mm for slowing units, 35 mm with a half turn (bar 100 mm) and 29 mm
    // with a quarter turn (bar 150 mm).
    kept_apart(4);
}

#[test]
fn crowds_of_driving_units_arrive_as_crowds_of_slowing_units_do_and_overlap_no_more() {
    // Over the five runs together, for slowing units, a pivot of a half turn
    // and a pivot of a quarter turn: 1760, 1836 and 1767 units arrive; 542,
    // 445 and 521 routes are given again; 4, 4 and 1 pairs stay 50 mm inside
    // each other for 11 ticks running, and no pair 100 mm.
    let runs = on_threads(0..RUNS.len(), measured);
    let [slowing, half, quarter]: [Outcome; 3] = std::array::from_fn(|turning| {
        runs.iter()
            .fold(Outcome::default(), |sum, run| sum.add(&run[turning]))
    });
    let all = format!("slowing {slowing:?}\nhalf {half:?}\nquarter {quarter:?}");
    for driving in [half, quarter] {
        assert!(
            driving.overlaps.pairs100 <= slowing.overlaps.pairs100 + 1,
            "{all}"
        );
        assert!(
            driving.overlaps.pairs50 <= slowing.overlaps.pairs50 + 2,
            "{all}"
        );
    }
    assert!(half.arrived >= slowing.arrived + 40, "{all}");
    assert!(quarter.arrived + 15 >= slowing.arrived, "{all}");
    assert!(half.new_routes + 50 <= slowing.new_routes, "{all}");
    assert!(quarter.new_routes <= slowing.new_routes + 10, "{all}");
}

#[test]
fn a_crowd_of_driving_units_built_twice_takes_the_same_places() {
    // One maze with units one gap wide, sent again when they report.
    for turning in &TURNINGS[1..] {
        let twice = on_threads([(), ()], |()| crowd(&RUNS[3], 1, *turning).1);
        // Every place, velocity, heading, speed and status of every tick.
        assert_eq!(twice[0].trace, twice[1].trace);
        assert_eq!(twice[0].events, twice[1].events);
    }
}
