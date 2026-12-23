//! The three towns of `town`, with every unit of both classes driving through
//! its turns, beside the same towns with every unit slowing for them.
//!
//! Each town is run as `town` runs it, with no new routes and with a new route
//! for each unit that reports, and each with `Turning::Slowing`, and with
//! `Turning::Driving` with a pivot of a half turn and of a quarter turn.
//! Overlaps are counted from the 300th tick on: the grid that the units start
//! in overlaps by design. The towns are run on threads, and a run is measured
//! once however many tests ask for it.

use std::sync::OnceLock;

use super::overlap::{Overlaps, Tally};
use super::support::*;
use super::town::run_turning;
use super::town_map::UNITS;

/// How the units of a run turn, in the order of [`measured`].
const TURNINGS: [Turning; 3] = [
    Turning::Slowing,
    Turning::Driving { pivot: Angle::HALF },
    Turning::Driving {
        pivot: Angle::QUARTER,
    },
];

/// The ticks at the start of a run whose overlaps are not counted.
const UNCOUNTED: usize = 299;

/// What came of one town with one way of turning.
#[derive(Clone, Copy, Debug, Default)]
struct Outcome {
    arrived: usize,
    /// Routes given again after `Stalled` or `NeedsRoute`.
    new_routes: usize,
    overlaps: Tally,
}

/// The town of `seed`, with or without new routes, with every unit turning as
/// `turning` says.
fn crossing(seed: u64, new_routes: bool, turning: Turning) -> Outcome {
    // The radii of `town_map`: the small units are in the even places of the
    // grid and the large ones in the odd places.
    let radii: Vec<Coord> = (0..UNITS)
        .map(|k| if k % 2 == 0 { 2000 } else { 3500 })
        .collect();
    let mut overlaps = Overlaps::from_tick(&radii, UNCOUNTED);
    let counts = run_turning(seed, new_routes, turning, &mut |places| {
        overlaps.tick(places.iter().copied());
    });
    Outcome {
        arrived: counts.arrived,
        new_routes: counts.new_routes,
        overlaps: overlaps.tally(),
    }
}

/// The towns of seeds 1 to 3, each for each of [`TURNINGS`].
fn measured(new_routes: bool) -> [[Outcome; 3]; 3] {
    static MEASURED: [OnceLock<[[Outcome; 3]; 3]>; 2] = [const { OnceLock::new() }; 2];
    *MEASURED[usize::from(new_routes)].get_or_init(|| {
        let cases = (1..=3_u64).flat_map(|seed| TURNINGS.map(|turning| (seed, turning)));
        let outcomes = on_threads(cases, |(seed, turning)| crossing(seed, new_routes, turning));
        std::array::from_fn(|town| std::array::from_fn(|turning| outcomes[3 * town + turning]))
    })
}

#[test]
fn driving_units_given_new_routes_arrive_in_the_towns_on_fewer_new_routes() {
    // Of 60 units, for seeds 1, 2 and 3: 57, 58 and 57 arrive slowing, on 78,
    // 74 and 65 new routes; 59, 60 and 60 with a pivot of a half turn, on 45,
    // 46 and 10; 60, 60 and 57 with a quarter turn, on 30, 58 and 49.
    let towns = measured(true);
    for (k, [slowing, half, quarter]) in towns.iter().enumerate() {
        let all = format!(
            "town {}: slowing {slowing:?}\nhalf {half:?}\nquarter {quarter:?}",
            k + 1
        );
        assert!(half.arrived >= 59, "{all}");
        assert!(4 * half.new_routes <= 3 * slowing.new_routes, "{all}");
        assert!(quarter.arrived >= slowing.arrived, "{all}");
    }
    let [slowing, _, quarter]: [usize; 3] =
        std::array::from_fn(|turning| towns.iter().map(|town| town[turning].new_routes).sum());
    assert!(
        4 * quarter <= 3 * slowing,
        "{quarter} new routes with a quarter turn, {slowing} slowing"
    );
}

#[test]
fn driving_units_given_no_new_routes_arrive_in_the_towns_about_as_well_as_slowing_ones_or_better() {
    // Of 60 units, for seeds 1, 2 and 3: 38, 33 and 48 arrive slowing, 37, 43
    // and 52 with a pivot of a half turn, and 37, 36 and 52 with a quarter
    // turn: 119, 132 and 125 together.
    let towns = measured(false);
    let [slowing, half, quarter]: [usize; 3] =
        std::array::from_fn(|turning| towns.iter().map(|town| town[turning].arrived).sum());
    assert!(
        half >= slowing + 8,
        "{half} with a half turn, {slowing} slowing"
    );
    assert!(
        quarter >= slowing,
        "{quarter} with a quarter turn, {slowing} slowing"
    );
    for (k, [slowing, half, quarter]) in towns.iter().enumerate() {
        for driving in [half, quarter] {
            assert!(
                driving.arrived + 2 >= slowing.arrived,
                "town {}: {driving:?} beside slowing {slowing:?}",
                k + 1
            );
        }
    }
}

#[test]
fn driving_units_in_the_towns_are_100_mm_deep_in_no_more_than_twice_as_many_pairs() {
    // Pairs that stayed 100 mm inside each other for 11 ticks running, over
    // the three towns together: with no new routes 66 slowing, 113 with a
    // pivot of a half turn and 82 with a quarter turn; with new routes 167,
    // 161 and 210.
    let made = on_threads([false, true], measured);
    let [no_new, new]: [[usize; 3]; 2] = std::array::from_fn(|handling| {
        std::array::from_fn(|turning| {
            made[handling]
                .iter()
                .map(|town| town[turning].overlaps.pairs100)
                .sum()
        })
    });
    let all = format!("with no new routes {no_new:?}, with new routes {new:?}");
    for turning in 1..TURNINGS.len() {
        assert!(no_new[turning] <= 2 * no_new[0], "{all}");
        // With new routes, no more than half as many again.
        assert!(2 * new[turning] <= 3 * new[0], "{all}");
    }
}
